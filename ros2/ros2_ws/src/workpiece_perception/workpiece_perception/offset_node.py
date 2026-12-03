"""offset_node: camera / probe measurement -> VALIDATED G54 correction -> LinuxCNC via cnc_bridge.

* camera: G54 X/Y = nominal corner transformed from 'fixture_nominal' into 'cnc_machine' with TF2,
  using the latest VALID, FRESH, CONFIDENT estimate; |correction| and |yaw| are bounded.
* probe:  G54 Z = current G54 Z + probed contact Z (work frame); |probed Z| is bounded.
Invalid / stale / out-of-bounds measurements never reach the controller.
"""
import math
import threading
import time

from geometry_msgs.msg import PointStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point  # noqa: F401 (registers PointStamped transforms)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from cell_interfaces.msg import WorkpiecePose
from cell_interfaces.srv import ApplyWorkOffset
from cnc_interfaces.msg import ControllerStatus
from cnc_interfaces.srv import SetWorkOffset

from cell_sim.layout import yaw_from_quat


def wait(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    return fut.result() if ev.wait(timeout) else None


class OffsetNode(Node):
    def __init__(self, layout):
        super().__init__('offset_node')
        p = self.declare_parameter
        self.max_age = float(p('max_age_s', 2.0).value)
        self.min_conf = float(p('min_confidence', 0.8).value)
        self.max_xy = float(p('max_xy_correction_mm', 3.0).value)
        self.max_yaw = math.radians(float(p('max_yaw_deg', 0.5).value))
        self.max_z = float(p('max_z_correction_mm', 1.0).value)
        self.g54_nominal_m = [v / 1000.0 for v in layout.g54_nominal_mm]
        self.est = None
        self.est_t = 0.0
        self.status = None
        cb = ReentrantCallbackGroup()
        # Only STATIC frames are needed (map -> cnc_machine -> fixture_nominal). A full TransformListener
        # would also ingest the 30 Hz sim-time /tf stream (and warn TF_OLD_DATA after a sim restart).
        self.tf = Buffer()
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(WorkpiecePose, '/perception/workpiece_pose', self._on_est, 10)
        self.create_subscription(ControllerStatus, '/cnc/status', lambda m: setattr(self, 'status', m), 10)
        self.cli = self.create_client(SetWorkOffset, '/cnc/set_work_offset', callback_group=cb)
        self.create_service(ApplyWorkOffset, '/perception/apply_work_offset', self._srv, callback_group=cb)

    def _on_tf_static(self, m):
        for t in m.transforms:
            self.tf.set_transform_static(t, 'tf_static')

    def _on_est(self, m):
        self.est, self.est_t = m, time.monotonic()

    def _fail(self, res, code, msg):
        res.success, res.code, res.message = False, code, msg
        self.get_logger().error(f'G54 update REFUSED: {code}: {msg}')
        return res

    def _srv(self, req, res):
        if self.status is None or not self.status.connected:
            return self._fail(res, 'CNC_REJECTED', 'no controller status')
        before = list(self.status.work_offset_m)
        res.g54_before_m = before
        if req.source == 'camera':
            e = self.est
            if e is None:
                return self._fail(res, 'NO_MEASUREMENT', 'no camera estimate received')
            if time.monotonic() - self.est_t > self.max_age:
                return self._fail(res, 'STALE', f'estimate older than {self.max_age} s')
            if not e.valid or e.confidence < self.min_conf:
                return self._fail(res, 'INVALID_MEASUREMENT', f'valid={e.valid} conf={e.confidence:.2f} {e.reason}')
            yaw = yaw_from_quat(e.pose.orientation)
            corr = [e.pose.position.x, e.pose.position.y, 0.0]
            if math.hypot(corr[0], corr[1]) * 1000 > self.max_xy or abs(yaw) > self.max_yaw:
                return self._fail(res, 'OUT_OF_BOUNDS', f'correction {corr[0]*1000:.2f},{corr[1]*1000:.2f} mm, '
                                  f'yaw {math.degrees(yaw):.2f} deg (limits {self.max_xy} mm, '
                                  f'{math.degrees(self.max_yaw)} deg)')
            pt = PointStamped()
            pt.header.frame_id = 'fixture_nominal'
            pt.point = e.pose.position
            try:
                in_machine = self.tf.transform(pt, 'cnc_machine', timeout=Duration(seconds=1.0))
            except Exception as ex:  # noqa: BLE001
                return self._fail(res, 'NO_MEASUREMENT', f'TF fixture_nominal->cnc_machine: {ex}')
            # point is in metres relative to spindle home == machine coordinates
            target = [in_machine.point.x, in_machine.point.y, before[2]]
            corr = [target[0] - self.g54_nominal_m[0], target[1] - self.g54_nominal_m[1], 0.0]
        elif req.source == 'probe':
            z = req.probed_z_work_m
            if not math.isfinite(z) or abs(z) * 1000 > self.max_z:
                return self._fail(res, 'OUT_OF_BOUNDS', f'probed Z {z*1000:.3f} mm (limit {self.max_z} mm)')
            target = [before[0], before[1], before[2] + z]
            corr = [0.0, 0.0, z]
        else:
            return self._fail(res, 'INVALID_MEASUREMENT', f'unknown source {req.source!r}')
        if not self.cli.wait_for_service(timeout_sec=3.0):
            return self._fail(res, 'CNC_REJECTED', 'cnc bridge unavailable')
        r = wait(self.cli.call_async(SetWorkOffset.Request(x_m=target[0], y_m=target[1], z_m=target[2])), 15.0)
        if r is None or not r.success:
            return self._fail(res, 'CNC_REJECTED', f'{r.code}: {r.message}' if r else 'timeout')
        res.success, res.code = True, 'OK'
        res.correction_m = corr
        res.g54_after_m = list(r.applied_m)
        res.message = (f'{req.source}: G54 {[round(v*1000, 3) for v in before]} -> '
                       f'{[round(v*1000, 3) for v in r.applied_m]} mm (read back)')
        self.get_logger().info(res.message)
        return res
