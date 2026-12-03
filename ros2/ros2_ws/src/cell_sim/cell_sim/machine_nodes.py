"""Simulated machine-side world: CNC axis follower and door/chuck actuators + sensors.

KINEMATIC models (documented in docs/SIMULATION.md):
  * CncFollower: Gazebo axes follow /cnc/joint_states (LinuxCNC feedback). Gazebo never plans CNC motion.
  * MachineIoSim: LinuxCNC outputs (door_open_req, chuck_clamp_req) drive Gazebo joints; the sensor
    inputs (door_is_open, ...) are computed from the Gazebo joint positions and written back to
    LinuxCNC through /cnc/sim/set_inputs. A door jam is injected by not moving the door.
"""
import json
import time

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from cnc_interfaces.msg import IoState
from cnc_interfaces.srv import SetSimInputs

from cell_sim.layout import Layout

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class CncFollower(Node):
    def __init__(self, layout):
        super().__init__('cnc_follower')
        self.sign = layout.sign
        self.pubs = [self.create_publisher(Float64, f'/cell/cnc/{a}_cmd', 10) for a in 'xyz']
        self.create_subscription(JointState, '/cnc/joint_states', self._on_joints, 10)

    def _on_joints(self, m):
        for i, pub in enumerate(self.pubs):
            pub.publish(Float64(data=self.sign[i] * m.position[i]))


class MachineIoSim(Node):
    def __init__(self, layout):
        super().__init__('machine_io_sim')
        self.door = layout.d['door']
        self.chuck = layout.d['chuck']
        self.resend_s = float(self.declare_parameter('resend_s', 1.0).value)
        self.io = None
        self.q = {}
        self.part_in_fixture = False
        self.jam_remaining = 0
        self.door_jammed = False
        self.last_door_req = None
        self.pending = 0.0      # start time of in-flight set_inputs; expires after resend_s (J-026)
        self.last_sent = None
        self.last_send_t = 0.0
        self.pub_door = self.create_publisher(Float64, '/cell/cnc/door_cmd', 10)
        self.pub_chuck = self.create_publisher(Float64, '/cell/cnc/chuck_cmd', 10)
        self.create_subscription(IoState, '/cnc/io_state', lambda m: setattr(self, 'io', m), 10)
        self.create_subscription(JointState, '/cell/cnc/joint_states', self._on_gz_joints, 10)
        self.create_subscription(String, '/sim/fault_plan', self._on_plan, LATCHED)
        self.create_subscription(String, '/sim/parts', self._on_parts, LATCHED)
        self.cli = self.create_client(SetSimInputs, '/cnc/sim/set_inputs')
        self.create_timer(0.05, self._tick, callback_group=MutuallyExclusiveCallbackGroup())

    def _on_gz_joints(self, m):
        for n, p in zip(m.name, m.position):
            self.q[n] = p

    def _on_plan(self, m):
        plan = json.loads(m.data)
        self.jam_remaining = int((plan.get('faults') or {}).get('door_jam', 0))
        if self.jam_remaining:
            self.get_logger().warning(f"SIM FAULT PLAN job {plan.get('job_id')}: door will jam on the next "
                                      f'{self.jam_remaining} open request(s)')

    def _on_parts(self, m):
        self.part_in_fixture = any(p['location'] == 'fixture' for p in json.loads(m.data)['parts'])

    def _out(self, name):
        return bool(self.io.output_values[self.io.output_names.index(name)])

    def _tick(self):
        if self.io is None:
            return
        door_req = self._out('door_open_req')
        if door_req and not self.last_door_req and self.last_door_req is not None:
            if self.jam_remaining > 0:
                self.jam_remaining -= 1
                self.door_jammed = True
                self.get_logger().warning(f'SIM FAULT: door JAMMED on this open request '
                                          f'({self.jam_remaining} more jam(s) planned)')
            else:
                self.door_jammed = False
        if not door_req:
            self.door_jammed = False
        self.last_door_req = door_req
        door_target = self.door['open_m'] if (door_req and not self.door_jammed) else self.door['closed_m']
        chuck_target = self.chuck['clamped_m'] if self._out('chuck_clamp_req') else self.chuck['released_m']
        self.pub_door.publish(Float64(data=door_target))
        self.pub_chuck.publish(Float64(data=chuck_target))

        if 'door_joint' not in self.q or 'chuck_jaw' not in self.q:
            return
        qd, qc = self.q['door_joint'], self.q['chuck_jaw']
        desired = {
            'door_is_open': qd > self.door['open_above_m'],
            'door_is_closed': qd < self.door['closed_below_m'],
            'chuck_clamped': qc > self.chuck['clamped_above_m'],
            'chuck_released': qc < self.chuck['released_below_m'],
            'part_present': self.part_in_fixture,
        }
        current = dict(zip(self.io.input_names, self.io.input_values))
        if all(current.get(k) == v for k, v in desired.items()):
            return
        now = time.monotonic()
        if (self.pending and now - self.pending < self.resend_s) or (desired == self.last_sent and now - self.last_send_t < self.resend_s):
            return
        if not self.cli.service_is_ready():
            return
        req = SetSimInputs.Request(names=list(desired), values=list(desired.values()))
        self.pending, self.last_sent, self.last_send_t = now, desired, now
        self.cli.call_async(req).add_done_callback(self._on_sent)

    def _on_sent(self, fut):
        self.pending = 0.0
        try:
            r = fut.result()
            if not r.success:
                self.get_logger().error(f'set_inputs failed: {r.code}: {r.message}', throttle_duration_sec=5.0)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'set_inputs call error: {e}', throttle_duration_sec=5.0)


