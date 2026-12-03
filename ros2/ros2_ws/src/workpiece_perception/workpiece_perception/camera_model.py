"""camera_model: DETERMINISTIC SIMULATED CAMERA (no rendering, no CV, not metrology).

Reads the TRUE seating error of the part in the fixture from the simulated world (part_world) and
publishes an estimate = truth + configured bias + seeded Gaussian noise, with a confidence/validity.
Frame: 'fixture_nominal' = where the stock's work-zero corner should be (nominal G54), axes aligned with
the machine. TF: map -> cnc_machine (spindle-home origin) -> fixture_nominal, published here (static).
"""
import json
import math
import random
import time

from geometry_msgs.msg import TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from cell_interfaces.msg import WorkpiecePose
from cell_interfaces.srv import GetPartTruth

from cell_sim.layout import quat_from_yaw



class CameraModel(Node):
    def __init__(self, layout):
        super().__init__('camera_model')
        p = self.declare_parameter
        self.rate = float(p('rate_hz', 2.0).value)
        self.noise_xy = float(p('noise_xy_mm', 0.05).value)
        self.noise_yaw = math.radians(float(p('noise_yaw_deg', 0.05).value))
        self.bias = [float(v) for v in p('bias_xy_mm', [0.0, 0.0]).value]
        self.rng = random.Random(int(p('seed', 7).value))
        self.conf = float(p('nominal_confidence', 0.95).value)
        self.faults = {}
        from cell_sim.machine_nodes import LATCHED
        self.create_subscription(String, '/sim/fault_plan',
                                 lambda m: setattr(self, 'faults', json.loads(m.data).get('faults') or {}), LATCHED)
        self.pub = self.create_publisher(WorkpiecePose, '/perception/workpiece_pose', 10)
        self.truth = self.create_client(GetPartTruth, '/sim/get_part_truth')
        self.pending = 0.0      # start time of in-flight truth request; expires after 3 s (J-026)
        self._static_tf(layout)
        self.create_timer(1.0 / self.rate, self._tick, callback_group=MutuallyExclusiveCallbackGroup())

    def _static_tf(self, layout):
        self.tfb = StaticTransformBroadcaster(self)
        home = layout.home
        g = layout.g54_nominal_mm
        tfs = []
        for parent, child, xyz in (('map', 'cnc_machine', home), ('cnc_machine', 'fixture_nominal', [v / 1000 for v in g])):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
            t.transform.rotation.w = 1.0
            tfs.append(t)
        self.tfb.sendTransform(tfs)

    def _tick(self):
        if (self.pending and time.monotonic() - self.pending < 3.0) or not self.truth.service_is_ready():
            return
        self.pending = time.monotonic()
        self.truth.call_async(GetPartTruth.Request(location='fixture')).add_done_callback(self._on_truth)

    def _on_truth(self, fut):
        self.pending = 0.0
        r = fut.result()
        m = WorkpiecePose()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'fixture_nominal'
        if r is None or not r.present:
            m.valid, m.reason = False, 'no part in fixture'
            self.pub.publish(m)
            return
        truth = json.loads(r.truth_json)
        dx, dy, _dz = truth['placement_error_mm']        # camera sees X/Y (and yaw); Z is for the probe
        m.part_id = r.part_id
        ex = dx + self.bias[0] + self.rng.gauss(0.0, self.noise_xy)
        ey = dy + self.bias[1] + self.rng.gauss(0.0, self.noise_xy)
        yaw = self.rng.gauss(0.0, self.noise_yaw)
        m.pose.position.x, m.pose.position.y = ex / 1000.0, ey / 1000.0
        q = quat_from_yaw(yaw)
        m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
        if self.faults.get('camera_invalid'):
            m.valid, m.confidence, m.reason = False, 0.2, 'SIM FAULT: occluded view (low confidence)'
        else:
            m.valid, m.confidence = True, self.conf
        self.pub.publish(m)
