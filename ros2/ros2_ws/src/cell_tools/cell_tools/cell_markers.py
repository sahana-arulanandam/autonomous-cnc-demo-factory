"""cell_markers: RViz visualisation of the whole cell (MarkerArray on /cell/markers).

Everything drawn comes from live sources, not from a second model of the cell:
  CNC spindle/gantry  <- /cnc/joint_states (LinuxCNC feedback), frame cnc_machine
  door, vise jaw      <- /cell/cnc/joint_states (Gazebo joints)
  AMR + loader        <- TF base_link (odometry) + /cell/amr/joint_states
  parts               <- /sim/parts (part_world locations)
  status panel        <- /cell/state (orchestrator), /cell/commander_feedback
Static geometry (stations, walls) comes from cell_layout.yaml.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from cell_sim.layout import Layout

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
STATE_COLOR = {'SAFE_STOP': (1.0, 0.15, 0.15), 'FAULT': (1.0, 0.55, 0.0), 'IDLE': (0.7, 0.7, 0.7),
               'COMPLETED': (0.2, 0.9, 0.3), 'AWAITING_APPROVAL': (1.0, 0.9, 0.2)}


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class CellMarkers(Node):
    def __init__(self):
        super().__init__('cell_markers')
        self.L = Layout(self.declare_parameter('layout_file', '').value)
        self.cnc_q = [0.0, 0.0, 0.0]
        self.gz_q = {}
        self.loader_q = 0.0
        self.parts = []
        self.cell = {}
        self.feedback = ''
        self.create_subscription(JointState, '/cnc/joint_states', lambda m: setattr(self, 'cnc_q', list(m.position[:3])), 10)
        self.create_subscription(JointState, '/cell/cnc/joint_states', self._on_gz, 10)
        self.create_subscription(JointState, '/cell/amr/joint_states', self._on_amr_joints, 10)
        self.create_subscription(String, '/sim/parts', lambda m: setattr(self, 'parts', json.loads(m.data)['parts']), LATCHED)
        self.create_subscription(String, '/cell/state', lambda m: setattr(self, 'cell', json.loads(m.data)), 10)
        self.create_subscription(String, '/cell/commander_feedback', lambda m: setattr(self, 'feedback', m.data), LATCHED)
        self.pub = self.create_publisher(MarkerArray, '/cell/markers', 10)
        self.static_pub = self.create_publisher(MarkerArray, '/cell/static_markers', LATCHED)
        self.static_pub.publish(self._static())
        self.create_timer(0.1, self._tick)

    def _on_gz(self, m):
        self.gz_q = dict(zip(m.name, m.position))

    def _on_amr_joints(self, m):
        if 'loader_joint' in m.name:
            self.loader_q = m.position[m.name.index('loader_joint')]

    # -------------------------------------------------------------- helpers
    def _m(self, ns, mid, typ, frame, xyz, scale, color, yaw=0.0, text=''):
        m = Marker()
        m.header.frame_id = frame
        m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in xyz)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color = color
        m.text = text
        return m

    def _static(self):
        ma = MarkerArray()
        for i, ob in enumerate(self.L.d['map']['obstacles']):
            x0, y0, x1, y1 = ob['box']
            h = ob.get('height', 0.5)
            ma.markers.append(self._m('cell', i, Marker.CUBE, 'map', ((x0 + x1) / 2, (y0 + y1) / 2, h / 2),
                                      (x1 - x0, y1 - y0, h), rgba(*ob.get('rgba', (0.6, 0.6, 0.6, 1.0)))))
            if ob['name'].isupper() or '(' in ob['name']:
                ma.markers.append(self._m('labels', i, Marker.TEXT_VIEW_FACING, 'map',
                                          ((x0 + x1) / 2, (y0 + y1) / 2, h + 0.25), (0, 0, 0.18),
                                          rgba(1, 1, 1), text=ob['name']))
        # CNC bed + fixture plate (machine frame: spindle home), stations' dock poses as arrows
        ma.markers.append(self._m('cell', 100, Marker.CUBE, 'cnc_machine', (0.0, 0.0, -0.24), (0.5, 0.5, 0.08),
                                  rgba(0.3, 0.3, 0.32)))
        ma.markers.append(self._m('cell', 101, Marker.CUBE, 'cnc_machine', (0.005, 0.005, -0.19), (0.12, 0.10, 0.02),
                                  rgba(0.7, 0.5, 0.1)))
        for j, (name, st) in enumerate(self.L.stations.items()):
            if 'dock' in st:
                x, y, yaw = st['dock']
                ma.markers.append(self._m('docks', j, Marker.ARROW, 'map', (x, y, 0.01), (0.35, 0.05, 0.02),
                                          rgba(0.3, 0.8, 1.0, 0.6), yaw=yaw))
        return ma

    def _part_pose(self, p):
        loc, slot = p['location'], p.get('slot', 0) or 0
        if loc == 'rack':
            x, y, z = self.L.loc['rack_slots'][slot]
            return 'map', (x, y, z)
        if loc == 'amr':
            return 'base_link', tuple(self.L.loc['amr_deck'])
        if loc == 'fixture':
            fx = self.L.fixture_world_pose()
            return 'map', tuple(fx[:3])
        if loc in ('output_accept', 'output_reject'):
            x, y, z = self.L.loc[loc]
            return 'map', (x, y, z + 0.021 * slot)
        x, y, z = self.L.loc.get(loc, self.L.loc['scrap'])
        return 'map', (x, y, z)

    # ----------------------------------------------------------------- tick
    def _tick(self):
        ma = MarkerArray()
        x, y, z = self.cnc_q
        ma.markers.append(self._m('cnc', 0, Marker.CUBE, 'cnc_machine', (x, 0.0, 0.32), (0.06, 0.9, 0.06), rgba(0.1, 0.3, 0.85)))
        ma.markers.append(self._m('cnc', 1, Marker.CYLINDER, 'cnc_machine', (x, y, z + 0.15), (0.07, 0.07, 0.30),
                                  rgba(0.55, 0.55, 0.6)))
        ma.markers.append(self._m('cnc', 2, Marker.CYLINDER, 'cnc_machine', (x, y, z - 0.025), (0.006, 0.006, 0.05),
                                  rgba(0.95, 0.1, 0.1)))
        door_q = self.gz_q.get('door_joint', 0.0)
        ma.markers.append(self._m('cnc', 3, Marker.CUBE, 'map', (4.95 + door_q, 1.86, 1.2), (0.6, 0.02, 0.8),
                                  rgba(0.3, 0.6, 0.9, 0.5)))
        jaw_q = self.gz_q.get('chuck_jaw', 0.0)
        ma.markers.append(self._m('cnc', 4, Marker.CUBE, 'cnc_machine', (0.005, -0.039 + jaw_q, -0.165), (0.08, 0.014, 0.03),
                                  rgba(0.95, 0.55, 0.0)))
        ma.markers.append(self._m('amr', 0, Marker.CUBE, 'base_link', (0, 0, 0.0), (0.5, 0.4, 0.14), rgba(0.95, 0.45, 0.0)))
        ma.markers.append(self._m('amr', 1, Marker.CUBE, 'base_link', (self.loader_q, 0, 0.08), (0.36, 0.08, 0.015),
                                  rgba(0.2, 0.2, 0.85)))
        ma.markers.append(self._m('amr', 2, Marker.ARROW, 'base_link', (0, 0, 0.1), (0.35, 0.04, 0.04), rgba(0.1, 0.1, 0.1)))
        for i, p in enumerate(self.parts):
            frame, xyz = self._part_pose(p)
            col = rgba(0.55, 0.8, 1.0) if p.get('machined') else rgba(0.8, 0.8, 0.83)
            ma.markers.append(self._m('parts', i, Marker.CUBE, frame, xyz, (0.05, 0.04, 0.02), col))
        ma.markers.extend(self._status_text())
        self.pub.publish(ma)

    def _status_text(self):
        c = self.cell
        st = c.get('orchestrator', 'no orchestrator')
        cnc, amr = c.get('cnc') or {}, c.get('amr') or {}
        # one marker per line: RViz renders multi-line text with very wide word spacing
        lines = [f"CNC demo - {st} - job {c.get('job_id') or '-'}",
                 f"CNC: {'connected' if cnc.get('connected') else 'NOT CONNECTED'} {cnc.get('task_state', '')}"
                 f"{' E-STOP' if cnc.get('estop') else ''} - {cnc.get('program', '')} {cnc.get('run_state', '')}",
                 f"{cnc.get('io', '')}",
                 f"AMR: {amr.get('state', '-')} to {amr.get('target') or '-'}, docked: {amr.get('docked_at') or '-'}"]
        if c.get('safe_stop'):
            lines.append(f"SAFE STOP: {c['safe_stop']}")
        if c.get('needs_operator'):
            lines.append(f"OPERATOR: {c['needs_operator']}")
        if self.feedback:
            lines.append(f"last command: {self.feedback}")
        col = STATE_COLOR.get(st, (0.4, 0.85, 1.0))
        out = []
        for i in range(8):                       # fixed ids so stale lines are overwritten with ''
            text = lines[i] if i < len(lines) else ''
            m = self._m('status', i, Marker.TEXT_VIEW_FACING, 'map', (3.0, 3.9, 2.4 - 0.25 * i),
                        (0, 0, 0.18), rgba(*col) if i == 0 else rgba(0.9, 0.9, 0.9), text=text)
            if not text.strip():                 # J-030: empty/whitespace text crashes RViz (Ogre vertex buffer)
                m.action = Marker.DELETE
            out.append(m)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = CellMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
