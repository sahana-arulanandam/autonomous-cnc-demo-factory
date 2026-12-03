"""INTEGRATION tier: real cnc_bridge (ROS 2) + real gateway + real LinuxCNC. No mocks.

Prerequisites: LinuxCNC + gateway running in linuxcnc-trixie, cnc_bridge running
(scripts/start_bridge.sh). Run via scripts/run_tests.sh integration.

The "world" (door sensors) is played by WorldResponder over ROS: it watches
/cnc/io_state and answers through /cnc/sim/set_inputs (simulation-only service),
the same path the Gazebo cell nodes will use in Phase 3.
"""
import os
import subprocess
import threading
import time

import pytest
import rclpy
import requests
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from cnc_interfaces.action import RunProgram
from cnc_interfaces.msg import ControllerStatus, IoState, ProgramState
from cnc_interfaces.srv import SetDigitalOutput, SetSimInputs, SetWorkOffset

GW = os.environ.get('GATEWAY_URL', 'http://127.0.0.1:5200')


def gw_get(path):
    r = requests.get(GW + path, timeout=2).json()
    assert r['ok'], r
    return r['result']


def gw_mdi(cmd):
    r = requests.post(GW + '/mdi', json={'command': cmd}, timeout=35).json()
    assert r['ok'], r


class Harness(Node):
    def __init__(self, ns=''):
        super().__init__('bridge_itest' + ns.replace('/', '_'))
        p = ns + '/cnc/'
        self.status = self.joints = self.io = self.program = None
        self.joint_log = []
        self.diag = {}
        self.create_subscription(ControllerStatus, p + 'status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(JointState, p + 'joint_states', self._on_joints, 50)
        self.create_subscription(IoState, p + 'io_state', lambda m: setattr(self, 'io', m), 10)
        self.create_subscription(ProgramState, p + 'program_state', lambda m: setattr(self, 'program', m), 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        self.set_output = self.create_client(SetDigitalOutput, p + 'set_output')
        self.set_offset = self.create_client(SetWorkOffset, p + 'set_work_offset')
        self.set_inputs = self.create_client(SetSimInputs, p + 'sim/set_inputs')
        self.enable = self.create_client(Trigger, p + 'enable')
        self.estop = self.create_client(Trigger, p + 'estop')
        self.run = ActionClient(self, RunProgram, p + 'run_program')

    def _on_joints(self, m):
        self.joints = m
        self.joint_log.append((time.monotonic(), list(m.position)))

    def _on_diag(self, m):
        for s in m.status:
            self.diag[s.name] = s


def wait_future(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    assert ev.wait(timeout), f'future not done within {timeout} s'
    return fut.result()


def call(client, req, timeout=15.0):
    assert client.wait_for_service(timeout_sec=5.0), f'{client.srv_name} not available'
    return wait_future(client.call_async(req), timeout)


def wait_for(pred, timeout, what):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        try:
            if pred():
                return
        except (AttributeError, TypeError, IndexError, KeyError):
            pass
        time.sleep(0.02)
    raise AssertionError(f'timed out after {timeout} s waiting for {what}')


def io_val(io, name):
    if name in io.output_names:
        return io.output_values[io.output_names.index(name)]
    return io.input_values[io.input_names.index(name)]


def inputs(h, **kv):
    r = call(h.set_inputs, SetSimInputs.Request(names=list(kv), values=[bool(v) for v in kv.values()]))
    assert r.success, (r.code, r.message)


class WorldResponder(threading.Thread):
    """Plays the door actuator + sensors via ROS (simulation-only service)."""

    def __init__(self, h, travel_s=0.3):
        super().__init__(daemon=True)
        self.h, self.travel_s = h, travel_s
        self.enabled = True
        self.stop = threading.Event()
        self.events = []

    def run(self):
        last = None
        while not self.stop.is_set():
            io = self.h.io
            if io is not None and self.enabled:
                req = io_val(io, 'door_open_req')
                if req != last:
                    if last is not None:
                        self.events.append(('open' if req else 'close', time.monotonic()))
                        inputs(self.h, door_is_open=0, door_is_closed=0)     # door travelling
                        time.sleep(self.travel_s)
                        inputs(self.h, door_is_open=int(req), door_is_closed=int(not req))
                    last = req
            elif not self.enabled:
                last = None
            time.sleep(0.02)


@pytest.fixture(scope='module')
def h():
    rclpy.init()
    node = Harness()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    wait_for(lambda: node.status is not None and node.io is not None, 10, 'bridge topics')
    if any(n == 'machine_io_sim' for n, _ns in node.get_node_names_and_namespaces()):
        pytest.skip('cell_sim is running: bridge-tier tests play the world themselves; '
                    'stop it (svc.sh stop sim) or run the sim tier instead')
    yield node
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def world(h):
    w = WorldResponder(h)
    w.start()
    yield w
    w.stop.set()
    w.join(2)


def run_program(h, program, timeout_s=0.0, cancel_after=None, result_timeout=120):
    assert h.run.wait_for_server(timeout_sec=5.0)
    feedback = []
    gh = wait_future(h.run.send_goal_async(RunProgram.Goal(program=program, timeout_s=timeout_s),
                                           feedback_callback=lambda f: feedback.append(f.feedback)), 10)
    assert gh.accepted, 'goal rejected'
    if cancel_after is not None:
        time.sleep(cancel_after)
        wait_future(gh.cancel_goal_async(), 10)
    res = wait_future(gh.get_result_async(), result_timeout)
    return res.status, res.result, feedback


def ensure_ready(h):
    if not (h.status.connected and h.status.task_state == 'ON' and h.status.all_homed):
        assert call(h.enable, Trigger.Request(), 40).success
    wait_for(lambda: h.status.task_state == 'ON' and h.status.all_homed, 5, 'machine ready')


# ----------------------------------------------------------------------------- tests
def test_01_status_and_joint_states_follow_controller_feedback(h):
    wait_for(lambda: h.status.connected and h.status.gateway_reachable, 5, 'connected status')
    ensure_ready(h)
    time.sleep(0.3)
    snap = gw_get('/status')
    for i in range(3):
        assert h.joints.position[i] == pytest.approx(snap['position']['joints_mm'][i] / 1000, abs=1e-9)
    assert h.joints.name == ['cnc_x_joint', 'cnc_y_joint', 'cnc_z_joint']
    gw_names = list(gw_get('/io/map')['outputs'])
    assert h.io.output_names == gw_names
    wait_for(lambda: h.diag['cnc_bridge: gateway'].level == DiagnosticStatus.OK, 3, 'gateway diag OK')
    wait_for(lambda: h.diag['cnc_bridge: controller'].level == DiagnosticStatus.OK, 3, 'controller diag OK')


def test_02_work_offset_service_confirmed_and_published(h):
    before = list(h.status.work_offset_m)
    target = [-0.0215, -0.0155, -0.1605]
    r = call(h.set_offset, SetWorkOffset.Request(x_m=target[0], y_m=target[1], z_m=target[2]))
    assert r.success, (r.code, r.message)
    assert list(r.applied_m) == pytest.approx(target, abs=1e-7)
    wait_for(lambda: list(h.status.work_offset_m) == pytest.approx(target, abs=1e-7), 2, 'status offset')
    snap = gw_get('/status')
    assert snap['offsets']['g5x_mm'] == pytest.approx([v * 1000 for v in target], abs=1e-4)
    r = call(h.set_offset, SetWorkOffset.Request(x_m=before[0], y_m=before[1], z_m=before[2]))
    assert r.success


def test_03_offset_out_of_bounds_rejected(h):
    r = call(h.set_offset, SetWorkOffset.Request(x_m=5.0, y_m=0.0, z_m=0.0))
    assert not r.success and r.code != 'ok' and r.message


def test_04_digital_output_service(h):
    for v in (True, False):
        r = call(h.set_output, SetDigitalOutput.Request(name='cycle_active', value=v))
        assert r.success, (r.code, r.message)
        wait_for(lambda: io_val(h.io, 'cycle_active') == v, 2, f'cycle_active={v} on io_state')
    r = call(h.set_output, SetDigitalOutput.Request(name='no_such_output', value=True))
    assert not r.success and r.code == 'unknown_io'


def test_05_run_program_position_feedback(h):
    gw_mdi('G53 G0 X0')
    h.joint_log.clear()
    status, res, fb = run_program(h, 'test/short_move.ngc')
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.reason)
    assert res.success and res.state == 'COMPLETED' and res.run_id
    assert res.final_position_machine_m[0] == pytest.approx(0.030, abs=1e-6)
    assert fb and all(f.run_id == res.run_id for f in fb)
    xs = [p[0] for _, p in h.joint_log]
    intermediate = {round(x, 4) for x in xs if 0.001 < x < 0.029}
    assert len(intermediate) >= 10, f'expected X to move through intermediate positions, saw {len(intermediate)}'
    # joint_states is sampled at 20 Hz: the last sample may predate the result by <= 1 period
    wait_for(lambda: abs(h.joints.position[0] - 0.030) < 1e-6, 0.5, 'joint_states at X=0.030')
    wait_for(lambda: h.program.run_id == res.run_id and h.program.state == 'COMPLETED', 3, 'program_state')
    assert h.program.end_marker_seen


def test_06_door_io_handshake_through_ros(h, world):
    inputs(h, door_is_open=0, door_is_closed=1)
    status, res, _ = run_program(h, 'test/door_cycle.ngc', result_timeout=30)
    assert status == GoalStatus.STATUS_SUCCEEDED, (res.state, res.fault_code, res.reason)
    assert [e for e, _ in world.events] == ['open', 'close']
    assert io_val(h.io, 'door_is_closed') and not io_val(h.io, 'door_open_req')


def test_07_door_jam_reports_fault_code(h, world):
    world.enabled = False                       # door never moves
    inputs(h, door_is_open=0, door_is_closed=1)
    t0 = time.monotonic()
    status, res, _ = run_program(h, 'test/door_cycle.ngc', result_timeout=30)
    dt = time.monotonic() - t0
    assert status == GoalStatus.STATUS_ABORTED
    assert res.state == 'FAILED' and res.fault_code == 'door_open_timeout', (res.state, res.fault_code, res.errors)
    assert 4.5 < dt < 10, dt                     # M66 Q5 in io_map timeouts
    assert call(h.set_output, SetDigitalOutput.Request(name='door_open_req', value=False)).success


def test_08_busy_rejected_and_cancel_aborts_controller(h):
    gw_mdi('G53 G0 X0')
    assert h.run.wait_for_server(timeout_sec=5.0)
    gh = wait_future(h.run.send_goal_async(RunProgram.Goal(program='test/long_move.ngc')), 10)
    assert gh.accepted
    wait_for(lambda: h.status.interp_state != 'IDLE', 3, 'run active')
    gh2 = wait_future(h.run.send_goal_async(RunProgram.Goal(program='test/short_move.ngc')), 10)
    assert not gh2.accepted, 'second goal must be rejected while a run is active'
    time.sleep(2.0)
    wait_future(gh.cancel_goal_async(), 10)
    res = wait_future(gh.get_result_async(), 15)
    assert res.status == GoalStatus.STATUS_CANCELED
    assert res.result.state == 'ABORTED'
    wait_for(lambda: h.status.interp_state == 'IDLE', 3, 'interp idle')
    x1 = h.joints.position[0]
    time.sleep(0.5)
    assert h.joints.position[0] == pytest.approx(x1, abs=1e-9), 'axis still moving after cancel'
    assert 0.005 < x1 < 0.059, x1               # stopped mid-way to X60


def test_09_bad_programs(h):
    status, res, _ = run_program(h, 'test/does_not_exist.ngc')
    assert status == GoalStatus.STATUS_ABORTED and res.state == 'REJECTED' and 'not_found' in res.reason
    status, res, _ = run_program(h, 'test/bad_syntax.ngc')
    assert status == GoalStatus.STATUS_ABORTED and not res.success
    assert res.state in ('REJECTED', 'FAILED') and (res.errors or res.reason)


def test_10_estop_reported_then_reenable(h):
    assert call(h.estop, Trigger.Request()).success
    wait_for(lambda: h.status.estop, 2, 'status estop')
    wait_for(lambda: h.diag['cnc_bridge: controller'].level == DiagnosticStatus.ERROR, 3, 'diag ERROR')
    status, res, _ = run_program(h, 'test/short_move.ngc')
    assert status == GoalStatus.STATUS_ABORTED and res.state == 'REJECTED'
    ensure_ready(h)
    wait_for(lambda: h.diag['cnc_bridge: controller'].level == DiagnosticStatus.OK, 3, 'diag OK')


def test_11_gateway_unreachable_handled(h):
    """Second bridge instance pointed at a closed port: real comm failure, nothing mocked."""
    cmd = ['ros2', 'run', 'cnc_bridge', 'cnc_bridge', '--ros-args', '-r', '__node:=cnc_bridge_dead',
           '-r', '__ns:=/dead', '-p', 'gateway_url:=http://127.0.0.1:5299', '-p', 'run_lost_timeout_s:=1.0']
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        d = Harness('/dead')
        ex = MultiThreadedExecutor(num_threads=2)
        ex.add_node(d)
        threading.Thread(target=ex.spin, daemon=True).start()
        wait_for(lambda: d.status is not None, 15, 'dead bridge status')
        assert not d.status.gateway_reachable and not d.status.connected and d.status.reason
        assert d.joints is None, 'must not publish joint states without a controller'
        wait_for(lambda: d.diag['cnc_bridge_dead: gateway'].level == DiagnosticStatus.ERROR, 5, 'diag ERROR')
        r = call(d.set_output, SetDigitalOutput.Request(name='cycle_active', value=True))
        assert not r.success and r.code == 'unreachable'
        status, res, _ = run_program(d, 'test/short_move.ngc', result_timeout=20)
        assert status == GoalStatus.STATUS_ABORTED and res.state == 'REJECTED' and 'unreachable' in res.reason
        ex.shutdown()
        d.destroy_node()
    finally:
        os.killpg(proc.pid, 2)
        proc.wait(10)
