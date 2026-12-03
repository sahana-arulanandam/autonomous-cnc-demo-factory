"""SIMULATION tier (Phase 3): real LinuxCNC + gateway + cnc_bridge + Gazebo + cell_sim nodes.

Nothing in this file plays the world: door/chuck motion and their sensors come from Gazebo joints
via machine_io_sim. Requires: svc.sh start bridge sim (LinuxCNC + gateway running in trixie).
"""
import json
import threading
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from cnc_interfaces.action import RunProgram
from cnc_interfaces.msg import ControllerStatus, IoState

from ros_helpers import call, gw_post, io_val, wait_for, wait_future

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class SimHarness(Node):
    def __init__(self):
        super().__init__('sim_itest')
        self.cnc = self.gz = self.io = self.status = None
        self.gz_log = []
        self.create_subscription(JointState, '/cnc/joint_states', lambda m: setattr(self, 'cnc', m), 10)
        self.create_subscription(JointState, '/cell/cnc/joint_states', self._on_gz, 50)
        self.create_subscription(IoState, '/cnc/io_state', lambda m: setattr(self, 'io', m), 10)
        self.create_subscription(ControllerStatus, '/cnc/status', lambda m: setattr(self, 'status', m), 10)
        self.plan_pub = self.create_publisher(String, '/sim/fault_plan', LATCHED)
        self.run = ActionClient(self, RunProgram, '/cnc/run_program')
        self.enable = self.create_client(Trigger, '/cnc/enable')

    def _on_gz(self, m):
        self.gz = dict(zip(m.name, m.position))
        self.gz_log.append((time.monotonic(), dict(self.gz)))

    def plan(self, job_id, faults):
        self.plan_pub.publish(String(data=json.dumps({'job_id': job_id, 'faults': faults})))


@pytest.fixture(scope='module')
def h():
    rclpy.init()
    node = SimHarness()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        wait_for(lambda: node.gz is not None and node.cnc is not None and node.io is not None, 15, 'sim topics')
    except AssertionError:
        pytest.skip('Gazebo/cell_sim not running (svc.sh start bridge sim)')
    if not (node.status.task_state == 'ON' and node.status.all_homed):
        assert call(node.enable, Trigger.Request(), 40).success
    node.plan(f'itest-{time.time():.0f}', {})
    yield node
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def run(h, program, timeout=60):
    assert h.run.wait_for_server(timeout_sec=5)
    gh = wait_future(h.run.send_goal_async(RunProgram.Goal(program=program)), 10)
    assert gh.accepted
    res = wait_future(gh.get_result_async(), timeout)
    return res.status, res.result


def test_01_gazebo_axes_follow_linuxcnc_feedback(h):
    gw_post('/mdi', {'command': 'G53 G0 X0 Y0'})
    h.gz_log.clear()
    status, res = run(h, 'test/short_move.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, res.state
    time.sleep(0.5)
    for i, j in enumerate(('cnc_x_joint', 'cnc_y_joint', 'cnc_z_joint')):
        assert h.gz[j] == pytest.approx(h.cnc.position[i], abs=2e-4), j
    xs = {round(s['cnc_x_joint'], 3) for _, s in h.gz_log}
    assert len([x for x in xs if 0.002 < x < 0.028]) >= 5, 'Gazebo X did not move through intermediate positions'


def test_02_door_handshake_through_gazebo(h):
    h.gz_log.clear()
    t0 = time.monotonic()
    status, res = run(h, 'test/door_cycle.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.fault_code, res.reason)
    door = [s['door_joint'] for _, s in h.gz_log]
    assert max(door) > 0.48, f'door never opened in Gazebo (max {max(door):.3f} m)'
    assert door[-1] < 0.02 and io_val(h.io, 'door_is_closed')
    print(f'door cycle through Gazebo took {time.monotonic() - t0:.1f} s')


def test_03_injected_door_jam_is_linuxcnc_m66_timeout(h):
    h.plan(f'itest-jam-{time.time():.0f}', {'door_jam': 1})
    time.sleep(0.5)
    h.gz_log.clear()
    status, res = run(h, 'test/door_cycle.ngc')
    assert status == GoalStatus.STATUS_ABORTED
    assert res.state == 'FAILED' and res.fault_code == 'door_open_timeout', (res.state, res.fault_code)
    assert max(s['door_joint'] for _, s in h.gz_log) < 0.02, 'jammed door moved'
    gw_post('/io/output', {'name': 'door_open_req', 'value': 0})
    # the jam was a one-shot: the next cycle works
    status, res = run(h, 'test/door_cycle.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.fault_code)


def test_04_chuck_clamp_release_through_gazebo(h):
    h.gz_log.clear()
    status, res = run(h, 'cell/secure_part.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.fault_code)
    assert h.gz['chuck_jaw'] > 0.0095 and io_val(h.io, 'chuck_clamped')
    status, res = run(h, 'cell/load_prep.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.fault_code)
    assert h.gz['chuck_jaw'] < 0.0005 and h.gz['door_joint'] > 0.48
    status, res = run(h, 'cell/close_door.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED
