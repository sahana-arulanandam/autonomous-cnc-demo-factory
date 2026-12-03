"""part_world: SIMULATED ground truth for workpieces (kinematic, labelled simulation-only).

* Tracks every stock part's location and moves its Gazebo model with set_pose.
* While a part is on the AMR it follows the AMR's ground-truth pose (no grasp physics).
* When a part is seated in the fixture it gets a (seeded) placement error; the TRUE stock-top Z is
  given to LinuxCNC's HAL probe comparator via /cnc/sim/set_probe_surface.
* Records the tool path LinuxCNC executes while the true tool tip is below the true stock top and
  derives the machined geometry (cell_sim/geometry.py) with the TRUE tool radius (nominal - wear).
* Exposes the truth to the inspection model (/sim/get_part_truth). Inspection adds measurement noise.
"""
import json
import math
import random
import threading
import time

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from cell_interfaces.srv import GetPartTruth, MovePart
from cnc_interfaces.msg import ControllerStatus
from cnc_interfaces.srv import SetProbeSurface

from cell_sim.geometry import boss_geometry
from cell_sim.layout import quat_from_yaw, yaw_from_quat
from cell_sim.machine_nodes import LATCHED

SINGLE = ('amr', 'fixture', 'inspection')
LOCATIONS = ('rack', 'amr', 'fixture', 'inspection', 'output_accept', 'output_reject', 'scrap')


def wait(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    if not ev.wait(timeout):
        return None
    return fut.result()


class PartWorld(Node):
    def __init__(self, layout):
        super().__init__('part_world')
        self.L = layout
        pe = layout.d['machine']['placement_error_mm']
        self.rng = random.Random(pe['seed'])
        self.pe = pe
        self.lock = threading.RLock()
        self.parts = [{'id': f'stock_{i + 1}', 'location': 'rack', 'slot': i, 'err_mm': [0.0, 0.0, 0.0],
                       'samples': [], 'r_true_mm': None}
                      for i in range(len(layout.loc['rack_slots']))]
        self.wear_mm = 0.0
        self.plan = {}
        self.plan_job = None
        self.amr_pose = None
        self.tool = 0
        cb = ReentrantCallbackGroup()
        self.pub_parts = self.create_publisher(String, '/sim/parts', LATCHED)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/cnc/joint_states', self._on_cnc_joints, 50)
        self.create_subscription(ControllerStatus, '/cnc/status', lambda m: setattr(self, 'tool', m.tool_in_spindle), 10)
        self.create_subscription(String, '/sim/fault_plan', self._on_plan, LATCHED)
        self.pose_cli = self.create_client(SetEntityPose, '/world/cell/set_pose', callback_group=cb)
        self.probe_cli = self.create_client(SetProbeSurface, '/cnc/sim/set_probe_surface', callback_group=cb)
        self.create_service(MovePart, '/sim/move_part', self._srv_move, callback_group=cb)
        self.create_service(GetPartTruth, '/sim/get_part_truth', self._srv_truth, callback_group=cb)
        self.create_service(Trigger, '/sim/operator_clear', self._srv_clear, callback_group=cb)
        self.create_service(Trigger, '/sim/sync_world', self._srv_sync, callback_group=cb)
        self.create_service(Trigger, '/sim/replace_tool', self._srv_replace_tool, callback_group=cb)
        self._follow_pending = 0.0     # in-flight set_pose start time; expires after 2 s (J-026)
        self.create_timer(0.1, self._follow_amr, callback_group=MutuallyExclusiveCallbackGroup())
        self._synced = False
        self._sync_lock = threading.Lock()
        self.create_timer(1.0, self._initial_sync, callback_group=cb)
        self._publish()

    # ------------------------------------------------------------------ state
    def _publish(self):
        with self.lock:
            data = {'parts': [{'id': p['id'], 'location': p['location'], 'slot': p['slot'],
                               'machined': bool(p['samples'])} for p in self.parts],
                    'tool_wear_mm': round(self.wear_mm, 4)}
        self.pub_parts.publish(String(data=json.dumps(data)))

    def _on_plan(self, m):
        plan = json.loads(m.data)
        with self.lock:
            if plan.get('job_id') == self.plan_job:
                return
            self.plan_job, self.plan = plan.get('job_id'), plan.get('faults') or {}
            add = float(self.plan.get('tool_wear_add_mm', 0.0))
            if add:
                self.wear_mm += add
                self.get_logger().warning(f'SIM FAULT: tool T1 wear +{add:.3f} mm (total {self.wear_mm:.3f} mm)')
        self._publish()

    def _on_odom(self, m):
        p = m.pose.pose
        self.amr_pose = (p.position.x, p.position.y, yaw_from_quat(p.orientation))

    def _on_cnc_joints(self, m):
        with self.lock:
            part = self._at('fixture')
            if part is None or self.tool not in self.L.cutting_tools:
                return
            tool = self.L.tools_true[self.tool]
            x, y, z = (v * 1000.0 for v in m.position[:3])
            top = self.L.stock_center_machine_mm(part['err_mm'])[2]
            tip = z - tool['length_mm']
            if tip < top - 0.001:
                part['samples'].append((x, y, tip))
                part['r_true_mm'] = tool['radius_mm'] - self.wear_mm

    def _at(self, location):
        for p in self.parts:
            if p['location'] == location:
                return p
        return None

    # ------------------------------------------------------------------ poses
    def _world_pose(self, part):
        loc = part['location']
        if loc == 'rack':
            x, y, z = self.L.loc['rack_slots'][part['slot']]
            return [x, y, z, 0.0]
        if loc == 'fixture':
            return self.L.fixture_world_pose(part['err_mm'])
        if loc in ('output_accept', 'output_reject'):
            x, y, z = self.L.loc[loc]
            return [x, y, z + 0.021 * part['slot'], 0.0]
        if loc == 'amr':
            if self.amr_pose is None:
                return None
            ax, ay, ayaw = self.amr_pose
            dx, dy, dz = self.L.loc['amr_deck']
            return [ax + dx * math.cos(ayaw) - dy * math.sin(ayaw), ay + dx * math.sin(ayaw) + dy * math.cos(ayaw),
                    dz, ayaw]
        x, y, z = self.L.loc[loc]
        return [x, y, z, 0.0]

    def _set_pose_async(self, name, pose):
        req = SetEntityPose.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = pose[:3]
        q = quat_from_yaw(pose[3])
        req.pose.orientation.x, req.pose.orientation.y, req.pose.orientation.z, req.pose.orientation.w = q
        return self.pose_cli.call_async(req)

    def _place(self, part, timeout=3.0):
        pose = self._world_pose(part)
        if pose is None or not self.pose_cli.wait_for_service(timeout_sec=timeout):
            return False
        r = wait(self._set_pose_async(part['id'], pose), timeout)
        return bool(r and r.success)

    def _follow_amr(self):
        if self._follow_pending and time.monotonic() - self._follow_pending < 2.0:
            return
        with self.lock:
            part = self._at('amr')
            pose = self._world_pose(part) if part else None
        if pose is None or not self.pose_cli.service_is_ready():
            return
        self._follow_pending = time.monotonic()
        self._set_pose_async(part['id'], pose).add_done_callback(lambda _f: setattr(self, '_follow_pending', 0.0))

    def _initial_sync(self):
        if self._synced or not self._sync_lock.acquire(blocking=False):
            return
        try:
            self._initial_sync_locked()
        finally:
            self._sync_lock.release()

    def _initial_sync_locked(self):
        if self._synced:
            return
        if self.pose_cli.service_is_ready() and self.probe_cli.service_is_ready():
            self._synced = self._sync()

    def _sync(self):
        ok = all(self._place(p) for p in self.parts if p['location'] != 'amr')
        ok = self._set_probe_surface() and ok
        self.get_logger().info(f'world synced (parts + probe surface): {ok}')
        return ok

    def _set_probe_surface(self):
        part = self._at('fixture')
        req = SetProbeSurface.Request()
        if part is not None and not self.plan.get('probe_miss'):
            req.present = True
            req.z_machine_m = self.L.stock_center_machine_mm(part['err_mm'])[2] / 1000.0
        elif part is not None:
            self.get_logger().warning('SIM FAULT: probe_miss -> no probe surface for the seated part')
        if not self.probe_cli.wait_for_service(timeout_sec=2.0):
            return False
        r = wait(self.probe_cli.call_async(req), 5.0)
        if not (r and r.success):
            self.get_logger().error(f'set_probe_surface failed: {r.code if r else "timeout"}')
            return False
        return True

    # --------------------------------------------------------------- services
    def _srv_move(self, req, res):
        src, dst = req.from_location, req.to_location
        with self.lock:
            if src not in LOCATIONS or dst not in LOCATIONS or src == dst or src.startswith('output'):
                res.code, res.message = 'INVALID', f'cannot move {src} -> {dst}'
                return res
            if src == 'rack':
                rack = sorted((p for p in self.parts if p['location'] == 'rack'), key=lambda p: p['slot'])
                if not rack:
                    self._restock()
                    rack = sorted((p for p in self.parts if p['location'] == 'rack'), key=lambda p: p['slot'])
                part = rack[0] if rack else None
            else:
                part = self._at(src)
            if part is None:
                res.code, res.message = 'NO_PART', f'no part at {src}'
                return res
            if dst in SINGLE and self._at(dst) is not None:
                res.code, res.message = 'DESTINATION_OCCUPIED', f'{dst} already holds {self._at(dst)["id"]}'
                return res
            part['location'] = dst
            if dst in ('output_accept', 'output_reject', 'scrap'):
                part['slot'] = sum(1 for p in self.parts if p['location'] == dst) - 1
            if dst == 'fixture':
                ov = self.plan.get('placement_mm')
                if ov is not None:
                    part['err_mm'] = [float(v) for v in ov]
                else:
                    xy, zm = self.pe['xy_max'], self.pe['z_max']
                    part['err_mm'] = [round(self.rng.uniform(-xy, xy), 3), round(self.rng.uniform(-xy, xy), 3),
                                      round(self.rng.uniform(-zm, zm), 3)]
                part['samples'] = []
                self.get_logger().info(f"{part['id']} seated in fixture, TRUE placement error "
                                       f"{part['err_mm']} mm (x, y, z)")
        ok = True
        if dst != 'amr':
            ok = self._place(part)
        if 'fixture' in (src, dst):
            ok = self._set_probe_surface() and ok
        self._publish()
        res.part_id = part['id']
        res.success = ok
        res.code = 'OK' if ok else 'SIM_ERROR'
        res.message = f"{part['id']}: {src} -> {dst}" + ('' if ok else ' (world update failed)')
        self.get_logger().info(res.message)
        return res

    def _restock(self):
        """Operator refills the rack with blanks (simulation convenience for long batches)."""
        done = [p for p in self.parts if p['location'] in ('output_accept', 'output_reject', 'scrap')]
        for i, p in enumerate(sorted(done, key=lambda p: p['id'])):
            p.update(location='rack', slot=i, samples=[], err_mm=[0.0, 0.0, 0.0], r_true_mm=None)
            self._place(p)
        self.get_logger().warning(f'SIM: operator restocked the rack with {len(done)} blank(s)')

    def _srv_truth(self, req, res):
        with self.lock:
            part = self._at(req.location) if req.location in SINGLE else None
            if part is None:
                return res
            res.present, res.part_id = True, part['id']
            c = self.L.stock_center_machine_mm(part['err_mm'])
            geo = None
            if part['samples'] and part['r_true_mm'] is not None:
                geo = boss_geometry(part['samples'], part['r_true_mm'], c[:2], c[2])
            res.truth_json = json.dumps({'part_id': part['id'], 'placement_error_mm': part['err_mm'],
                                         'tool_radius_true_mm': part['r_true_mm'], 'geometry': geo})
        return res

    def _srv_clear(self, _req, res):
        with self.lock:
            moved = []
            for p in self.parts:
                if p['location'] in SINGLE:
                    p['location'] = 'scrap'
                    p['slot'] = sum(1 for q in self.parts if q['location'] == 'scrap') - 1
                    moved.append(p['id'])
        for pid in moved:
            self._place(next(p for p in self.parts if p['id'] == pid))
        self._set_probe_surface()
        self._publish()
        res.success = True
        res.message = f'SIM operator removed {moved or "nothing"} to scrap'
        self.get_logger().warning(res.message)
        return res

    def _srv_replace_tool(self, _req, res):
        with self.lock:
            old, self.wear_mm = self.wear_mm, 0.0
        self._publish()
        res.success, res.message = True, f'SIM operator fitted a new T1 (wear {old:.3f} -> 0 mm)'
        self.get_logger().warning(res.message)
        return res

    def _srv_sync(self, _req, res):
        res.success = self._sync()
        res.message = 'parts and probe surface re-applied' if res.success else 'sync failed'
        return res
