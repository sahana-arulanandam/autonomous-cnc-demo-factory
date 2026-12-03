"""rviz_commander: control the cell from RViz2 (interactive marker 'CELL CONTROL', right-click menu).

Menu actions go to the job manager (the same API as the CLI), so approval stays a recorded
human action. HTTP runs in a worker thread: menu callbacks never block the executor.
"""
import queue
import threading

import rclpy
from interactive_markers import InteractiveMarkerServer, MenuHandler
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker

from cell_tools import jm

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
LABELS = {'nominal': 'nominal job', 'door_jam_1': 'door jam (1x, recovers)', 'door_jam_3': 'door jam (3x, escalates)',
          'nav_block_1': 'route blocked (1x, recovers)', 'nav_block_persistent': 'route blocked (escalates)',
          'program_abort': 'program abort @3 s', 'estop': 'e-stop @3 s', 'probe_miss': 'probe miss',
          'tool_wear': 'tool wear +0.04 mm', 'measurement_bias': 'measurement bias +0.5 mm',
          'measurement_invalid': 'invalid measurement', 'camera_invalid': 'camera invalid'}


class RvizCommander(Node):
    def __init__(self):
        super().__init__('rviz_commander')
        p = self.declare_parameter
        self.base = p('job_manager_url', jm.JM).value
        self.pos = [float(v) for v in p('marker_position', [2.6, -2.85, 1.1]).value]
        self.fb = self.create_publisher(String, '/cell/commander_feedback', LATCHED)
        self.q = queue.Queue()
        threading.Thread(target=self._worker, daemon=True).start()
        self.server = InteractiveMarkerServer(self, 'cell_control')
        self.menu = MenuHandler()
        sub = self.menu.insert('Submit job')
        for key, label in LABELS.items():
            self.menu.insert(label, parent=sub, callback=self._cb(('submit', key)))
        self.menu.insert('submit INVALID program (G999)', parent=sub, callback=self._cb(('submit_invalid', None)))
        self.menu.insert('Approve oldest waiting job', callback=self._cb(('approve', None)))
        self.menu.insert('Reject oldest waiting job', callback=self._cb(('reject', None)))
        op = self.menu.insert('Operator')
        for cmd in jm.OPERATOR:
            self.menu.insert(cmd.replace('_', ' ') + (' (SIM)' if 'estop' in cmd else ''), parent=op,
                             callback=self._cb(('operator', cmd)))
        self._make_marker()
        self._say('ready: right-click the CELL CONTROL box')

    def _make_marker(self):
        im = InteractiveMarker()
        im.header.frame_id = 'map'
        im.name, im.description, im.scale = 'cell_control', 'CELL CONTROL (right-click)', 0.6
        im.pose.position.x, im.pose.position.y, im.pose.position.z = self.pos
        box = Marker(type=Marker.CUBE)
        box.scale.x, box.scale.y, box.scale.z = 0.5, 0.25, 0.25
        box.color.r, box.color.g, box.color.b, box.color.a = 0.1, 0.75, 0.3, 0.9
        c = InteractiveMarkerControl(interaction_mode=InteractiveMarkerControl.MENU, always_visible=True,
                                     name='menu', description='CELL CONTROL')
        c.markers.append(box)
        im.controls.append(c)
        self.server.insert(im)
        self.menu.apply(self.server, im.name)
        self.server.applyChanges()

    def _cb(self, action):
        return lambda _feedback: self.q.put(action)

    def _say(self, text):
        self.get_logger().info(text)
        self.fb.publish(String(data=text))

    def _worker(self):
        while True:
            kind, arg = self.q.get()
            try:
                if kind == 'submit':
                    j = jm.submit(f'rviz-{arg}', jm.PRESETS[arg], base=self.base)
                    self._say(f"submitted {j['id']} ({LABELS[arg]}); approve it once validated")
                elif kind == 'submit_invalid':
                    j = jm.submit('rviz-invalid', {}, template='broken_g999', base=self.base)
                    self._say(f"submitted {j['id']} (invalid program: LinuxCNC validation must reject it)")
                elif kind in ('approve', 'reject'):
                    j = jm.oldest(('AWAITING_APPROVAL', 'NEEDS_REAPPROVAL'), base=self.base)
                    if j is None:
                        self._say(f'nothing to {kind}: no job is awaiting (re)approval')
                        continue
                    jm.act(j['id'], kind, operator='rviz', base=self.base)
                    self._say(f"{kind}d {j['id']} ({j['name']})")
                elif kind == 'operator':
                    jm.operator(arg, who='rviz', base=self.base)
                    self._say(f'operator command queued: {arg}')
            except jm.JobManagerError as e:
                self._say(f'FAILED: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = RvizCommander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
