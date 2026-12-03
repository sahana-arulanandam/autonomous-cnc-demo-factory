"""cnc_bridge: ROS 2 <-> LinuxCNC gateway (HTTP).

Threading model (no blocking work in timer/subscription callbacks):
  * A dedicated poll thread fetches GET /status at `status_rate_hz` and publishes
    status, joint states and I/O. HTTP latency never stalls the executor.
  * Services and the RunProgram action run in a ReentrantCallbackGroup on a
    MultiThreadedExecutor; each does bounded HTTP calls (explicit timeouts).
  * diagnostic_updater runs on the executor and only reads cached state.

The bridge never sequences the cell workflow (that is factory_orchestrator's job).
"""
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import Updater
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
import json

from cnc_interfaces.action import RunProgram
from cnc_interfaces.msg import ControllerStatus, IoState, ProgramState
from cnc_interfaces.srv import (SetDigitalOutput, SetProbeSurface, SetSimInputs, SetToolOffset,
                                SetWorkOffset, ValidateProgram)

from cnc_bridge import convert
from cnc_bridge.gateway_client import GatewayClient, GatewayError, GatewayUnreachable

TERMINAL_STATES = ('COMPLETED', 'FAILED', 'ABORTED', 'TIMEOUT', 'ESTOPPED', 'DISCONNECTED')


class CncBridge(Node):
    def __init__(self, **node_kwargs):
        super().__init__('cnc_bridge', **node_kwargs)
        p = self.declare_parameter
        self.gateway_url = p('gateway_url', 'http://127.0.0.1:5200').value
        self.status_rate_hz = float(p('status_rate_hz', 20.0).value)
        self.poll_timeout_s = float(p('poll_timeout_s', 0.5).value)
        self.command_timeout_s = float(p('command_timeout_s', 10.0).value)
        self.enable_timeout_s = float(p('enable_timeout_s', 30.0).value)
        self.validate_timeout_s = float(p('validate_timeout_s', 30.0).value)
        self.program_refresh_s = float(p('program_refresh_s', 0.5).value)
        self.feedback_rate_hz = float(p('feedback_rate_hz', 5.0).value)
        self.run_lost_timeout_s = float(p('run_lost_timeout_s', 5.0).value)
        self.stale_after_s = float(p('stale_after_s', 1.0).value)
        self.unreachable_after = int(p('unreachable_after_failures', 3).value)
        self.joint_names = list(p('joint_names', ['cnc_x_joint', 'cnc_y_joint', 'cnc_z_joint']).value)
        self.frame_id = p('frame_id', 'cnc_base').value

        self.gw = GatewayClient(self.gateway_url, self.poll_timeout_s)

        # cached state (guarded by _lock), read by diagnostics
        self._lock = threading.Lock()
        self._last_ok = None            # monotonic time of last successful poll
        self._last_snap = None
        self._last_error = 'no poll yet'
        self._latency_s = 0.0
        self._consecutive_failures = 0
        self._was_reachable = None
        self._was_connected = None
        self._run_id = None
        self._last_program_fetch = 0.0
        self._active_goal = None
        self._goal_lock = threading.Lock()

        self.pub_status = self.create_publisher(ControllerStatus, 'cnc/status', 10)
        self.pub_program = self.create_publisher(ProgramState, 'cnc/program_state', 10)
        self.pub_joints = self.create_publisher(JointState, 'cnc/joint_states', 10)
        self.pub_io = self.create_publisher(IoState, 'cnc/io_state', 10)

        cmd_group = ReentrantCallbackGroup()
        self.create_service(SetDigitalOutput, 'cnc/set_output', self._srv_set_output, callback_group=cmd_group)
        self.create_service(SetWorkOffset, 'cnc/set_work_offset', self._srv_set_work_offset, callback_group=cmd_group)
        self.create_service(SetSimInputs, 'cnc/sim/set_inputs', self._srv_set_inputs, callback_group=cmd_group)
        self.create_service(Trigger, 'cnc/enable', self._srv_enable, callback_group=cmd_group)
        self.create_service(Trigger, 'cnc/estop', self._srv_estop, callback_group=cmd_group)
        self.create_service(Trigger, 'cnc/abort', self._srv_abort, callback_group=cmd_group)
        self.create_service(SetToolOffset, 'cnc/set_tool_offset', self._srv_set_tool, callback_group=cmd_group)
        self.create_service(ValidateProgram, 'cnc/validate_program', self._srv_validate, callback_group=cmd_group)
        # SIMULATION ONLY: stand-ins for physical wiring / world truth
        self.create_service(SetProbeSurface, 'cnc/sim/set_probe_surface', self._srv_probe_surface,
                            callback_group=cmd_group)
        self.create_service(SetBool, 'cnc/sim/set_ext_estop', self._srv_ext_estop, callback_group=cmd_group)
        self._action = ActionServer(
            self, RunProgram, 'cnc/run_program', execute_callback=self._execute_run,
            goal_callback=self._goal_cb, cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=cmd_group)

        self.diag = Updater(self)
        self.diag.setHardwareID('linuxcnc-gateway ' + self.gateway_url)
        self.diag.add('gateway', self._diag_gateway)
        self.diag.add('controller', self._diag_controller)

        self._stop = threading.Event()
        self._poll_thread = threading.Thread(target=self._poll_loop, name='gateway_poll', daemon=True)
        self._poll_thread.start()
        self.get_logger().info(f'cnc_bridge -> {self.gateway_url} @ {self.status_rate_hz:.0f} Hz')

    # ------------------------------------------------------------------ polling
    def _poll_loop(self):
        period = 1.0 / self.status_rate_hz
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self._poll_once()
            except Exception as e:  # never let the poll thread die silently (J-015)
                with self._lock:
                    self._last_error = f'poll loop exception: {type(e).__name__}: {e}'
                self.get_logger().error(self._last_error, throttle_duration_sec=5.0)
            next_t += period
            delay = next_t - time.monotonic()
            if delay < 0:                       # overran (e.g. HTTP timeout): don't burst
                next_t = time.monotonic()
                delay = 0
            self._stop.wait(delay)

    def _poll_once(self):
        t0 = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        try:
            snap = self.gw.get('/status')
        except GatewayError as e:              # includes GatewayUnreachable
            with self._lock:
                self._consecutive_failures += 1
                fails = self._consecutive_failures
                self._last_error = str(e)
            if fails < self.unreachable_after:
                # a single slow/failed poll (host stall) is not yet "unreachable"
                self.get_logger().warning(f'status poll failed ({fails}/{self.unreachable_after}): {e}')
                return
            self._log_transition(False, False, str(e))
            self.pub_status.publish(convert.unreachable_status_msg(stamp, str(e)))
            return
        latency = time.monotonic() - t0
        with self._lock:
            self._last_ok = time.monotonic()
            self._last_snap = snap
            self._latency_s = latency
            self._consecutive_failures = 0
        connected = bool(snap.get('connected'))
        self._log_transition(True, connected, snap.get('reason', ''))
        self.pub_status.publish(convert.status_msg(snap, stamp, latency))
        if not connected:
            return      # never publish stale joints/I-O as if they were live
        js = JointState()
        js.header.stamp = stamp
        js.header.frame_id = self.frame_id
        js.name = self.joint_names
        js.position = convert.joint_positions_m(snap)
        self.pub_joints.publish(js)
        self.pub_io.publish(convert.io_msg(snap, stamp))
        self._maybe_publish_program(snap, stamp)

    def _maybe_publish_program(self, snap, stamp):
        prog = snap.get('program') or {}
        run_id = prog.get('run_id')
        running = prog.get('run_state') == 'RUNNING'
        now = time.monotonic()
        if run_id == self._run_id and not running and now - self._last_program_fetch < self.program_refresh_s:
            return
        if running and now - self._last_program_fetch < 1.0 / self.feedback_rate_hz:
            return
        self._last_program_fetch = now
        rec = None
        if run_id:
            try:
                rec = self.gw.get('/program/run?run_id=' + run_id)
            except GatewayError as e:
                self.get_logger().warning(f'program state fetch failed: {e}', throttle_duration_sec=5.0)
                return
        self._run_id = run_id
        self.pub_program.publish(convert.program_msg(rec, stamp, prog.get('current_line', 0)))

    def _log_transition(self, reachable, connected, reason):
        # rclpy pins a severity to each call site: one call per severity (J-015)
        log = self.get_logger()
        if reachable != self._was_reachable:
            if reachable:
                log.info('gateway reachable')
            else:
                log.error(f'gateway UNREACHABLE: {reason}')
            self._was_reachable = reachable
            if not reachable:
                self._was_connected = None
        if reachable and connected != self._was_connected:
            if connected:
                log.info('LinuxCNC connected')
            else:
                log.error(f'LinuxCNC NOT connected: {reason}')
            self._was_connected = connected

    # -------------------------------------------------------------- diagnostics
    def _diag_gateway(self, stat):
        with self._lock:
            last_ok, err, lat, fails = self._last_ok, self._last_error, self._latency_s, self._consecutive_failures
        age = None if last_ok is None else time.monotonic() - last_ok
        if not self._poll_thread.is_alive():
            stat.summary(DiagnosticStatus.ERROR, 'bridge poll thread is not running')
        elif age is None:
            stat.summary(DiagnosticStatus.ERROR, f'never reached gateway: {err}')
        elif age > self.stale_after_s:
            stat.summary(DiagnosticStatus.ERROR, f'no gateway answer for {age:.1f} s: {err}')
        elif lat > 0.5 * self.poll_timeout_s:
            stat.summary(DiagnosticStatus.WARN, f'slow gateway ({lat * 1000:.0f} ms)')
        else:
            stat.summary(DiagnosticStatus.OK, 'gateway reachable')
        stat.add('url', self.gateway_url)
        stat.add('latency_ms', f'{lat * 1000:.1f}')
        stat.add('consecutive_failures', str(fails))
        stat.add('last_ok_age_s', 'never' if age is None else f'{age:.2f}')
        return stat

    def _diag_controller(self, stat):
        with self._lock:
            snap, last_ok = self._last_snap, self._last_ok
        if snap is None or last_ok is None or time.monotonic() - last_ok > self.stale_after_s:
            stat.summary(DiagnosticStatus.STALE, 'no fresh controller status')
            return stat
        if not snap.get('connected'):
            stat.summary(DiagnosticStatus.ERROR, f"LinuxCNC not connected: {snap.get('reason')}")
            return stat
        m = snap['machine']
        prog = snap.get('program') or {}
        if m['estop'] or m.get('ext_estop_pressed'):
            stat.summary(DiagnosticStatus.ERROR, 'e-stop active' + (' (external)' if m.get('ext_estop_pressed') else ''))
        elif m['task_state'] != 'ON' or not m['all_homed']:
            stat.summary(DiagnosticStatus.WARN, f"not ready: task_state={m['task_state']} homed={m['all_homed']}")
        else:
            stat.summary(DiagnosticStatus.OK, f"ready ({m['interp_state']})")
        for k in ('task_state', 'task_mode', 'interp_state', 'exec_state', 'all_homed', 'paused'):
            stat.add(k, str(m.get(k)))
        stat.add('run_id', str(prog.get('run_id')))
        stat.add('run_state', str(prog.get('run_state')))
        stat.add('milltask_pid', str((snap.get('processes') or {}).get('milltask')))
        return stat

    # ----------------------------------------------------------------- services
    def _call(self, method, path, body=None, timeout_s=None):
        """Run one gateway command. Returns (result, code, message)."""
        t = self.command_timeout_s if timeout_s is None else timeout_s
        try:
            if method == 'GET':
                return self.gw.get(path, timeout_s=t), 'ok', ''
            return self.gw.post(path, body, timeout_s=t), 'ok', ''
        except GatewayError as e:
            self.get_logger().warning(f'{method} {path} failed: {e.code}: {e.message}')
            return None, e.code, e.message

    def _srv_set_output(self, req, res):
        r, res.code, res.message = self._call('POST', '/io/output', {'name': req.name, 'value': int(req.value)})
        res.success = r is not None
        if res.success:
            res.message = f'{req.name}={int(req.value)} confirmed by controller'
        return res

    def _srv_set_work_offset(self, req, res):
        body = {'x_mm': convert.m_to_mm(req.x_m), 'y_mm': convert.m_to_mm(req.y_m), 'z_mm': convert.m_to_mm(req.z_m)}
        r, res.code, res.message = self._call('POST', '/offsets/work', body)
        res.success = r is not None
        if res.success:
            res.applied_m = convert.mm3_to_m(r['after_mm'])
            res.message = 'G54 updated and read back'
        return res

    def _srv_set_inputs(self, req, res):
        if len(req.names) != len(req.values):
            res.success, res.code, res.message = False, 'invalid_request', 'names/values length mismatch'
            return res
        body = {'inputs': {n: int(v) for n, v in zip(req.names, req.values)}}
        r, res.code, res.message = self._call('POST', '/io/inputs', body)
        res.success = r is not None
        return res

    def _srv_enable(self, _req, res):
        r, code, msg = self._call('POST', '/machine/enable', timeout_s=self.enable_timeout_s)
        res.success = r is not None
        res.message = 'machine ON and homed (confirmed)' if res.success else f'{code}: {msg}'
        return res

    def _srv_estop(self, _req, res):
        r, code, msg = self._call('POST', '/machine/estop')
        res.success = r is not None
        res.message = 'e-stop confirmed' if res.success else f'{code}: {msg}'
        return res

    def _srv_abort(self, _req, res):
        r, code, msg = self._call('POST', '/program/abort', {'reason': 'abort requested via ROS /cnc/abort'})
        res.success = r is not None
        res.message = 'abort confirmed (interpreter idle)' if res.success else f'{code}: {msg}'
        return res

    def _srv_set_tool(self, req, res):
        body = {'tool': int(req.tool)}
        if req.set_radius:
            body['radius_mm'] = convert.m_to_mm(req.radius_m)
        if req.set_length:
            body['length_mm'] = convert.m_to_mm(req.length_m)
        r, res.code, res.message = self._call('POST', '/offsets/tool', body)
        res.success = r is not None
        if res.success:
            after = r['after']
            res.radius_m = after['diameter_mm'] / 2.0 * convert.MM_TO_M
            res.length_m = after['length_mm'] * convert.MM_TO_M
            res.message = f"T{req.tool} R={after['diameter_mm'] / 2:.4f} mm L={after['length_mm']:.4f} mm (read back)"
        return res

    def _srv_validate(self, req, res):
        program = req.program
        if req.content:
            name = req.name if req.name.endswith('.ngc') else req.name + '.ngc'
            r, res.code, res.message = self._call('POST', '/program/upload', {'name': name, 'content': req.content})
            if r is None:
                res.success = False
                return res
            program = 'jobs/' + name
        r, res.code, res.message = self._call('POST', '/program/validate', {'program': program},
                                              timeout_s=self.validate_timeout_s)
        res.success = r is not None
        res.program = program
        if res.success:
            res.valid = bool(r['valid'])
            res.problems = [str(x) for x in r.get('problems') or []]
            res.details_json = json.dumps(r)
            res.message = 'valid' if res.valid else '; '.join(res.problems)[:500]
        return res

    def _srv_probe_surface(self, req, res):
        z = convert.m_to_mm(req.z_machine_m) if req.present else None
        r, res.code, res.message = self._call('POST', '/sim/probe_surface', {'z_machine_mm': z})
        res.success = r is not None
        return res

    def _srv_ext_estop(self, req, res):
        r, code, msg = self._call('POST', '/sim/estop', {'pressed': bool(req.data)})
        res.success = r is not None
        res.message = (f"external e-stop {'PRESSED' if req.data else 'released'} (simulated button)"
                       if res.success else f'{code}: {msg}')
        return res

    # ------------------------------------------------------------------- action
    def _goal_cb(self, goal):
        with self._goal_lock:
            if self._active_goal is not None:
                self.get_logger().warning(f'rejecting RunProgram {goal.program!r}: a run is already active')
                return GoalResponse.REJECT
            self._active_goal = goal.program
        return GoalResponse.ACCEPT

    def _execute_run(self, gh):
        try:
            return self._run_program(gh)
        finally:
            with self._goal_lock:
                self._active_goal = None

    def _finish(self, gh, result, state, reason='', **kw):
        result.state = state
        result.reason = reason or result.reason
        for k, v in kw.items():
            setattr(result, k, v)
        result.success = state == 'COMPLETED'
        if result.success:
            gh.succeed()
        elif gh.is_cancel_requested and state == 'ABORTED':
            gh.canceled()
        else:
            gh.abort()
        self.get_logger().info(f'RunProgram {gh.request.program!r} -> {state} {result.fault_code} {result.reason}')
        return result

    def _run_program(self, gh):
        goal = gh.request
        result = RunProgram.Result()
        body = {'program': goal.program}
        if goal.timeout_s > 0:
            body['timeout_s'] = goal.timeout_s
        rec, code, msg = self._call('POST', '/program/run', body)
        if rec is None:
            return self._finish(gh, result, 'REJECTED', f'{code}: {msg}')
        run_id = rec['run_id']
        result.run_id = run_id
        self.get_logger().info(f'RunProgram {goal.program!r} started, run_id={run_id}')
        t0 = time.monotonic()
        lost_since = None
        abort_sent = False
        fb = RunProgram.Feedback(run_id=run_id)
        period = 1.0 / self.feedback_rate_hz
        while rclpy.ok():
            if gh.is_cancel_requested and not abort_sent:
                _, code, msg = self._call('POST', '/program/abort', {'reason': 'RunProgram goal canceled'})
                abort_sent = True
                if code != 'ok':
                    self.get_logger().error(f'abort after cancel failed: {code}: {msg}')
            try:
                rec = self.gw.get('/program/run?run_id=' + run_id)
                lost_since = None
            except GatewayError as e:
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since > self.run_lost_timeout_s:
                    return self._finish(gh, result, 'BRIDGE_ERROR',
                                        f'lost gateway for {self.run_lost_timeout_s:.0f} s during run: {e}')
                time.sleep(period)
                continue
            state = rec['state']
            if state in TERMINAL_STATES:
                return self._finish(
                    gh, result, state, rec.get('reason') or '',
                    fault_code=rec.get('fault_code') or '',
                    errors=[str(x) for x in rec.get('errors') or []],
                    duration_s=float(rec.get('duration_s') or 0.0),
                    messages=[str(m.get('text', '')) for m in rec.get('messages') or [] if not m.get('is_error')],
                    completion_source=rec.get('completion_source') or '',
                    probe_z_valid=rec.get('probe_z_work_mm') is not None,
                    probe_z_work_m=convert.m_from_mm(rec.get('probe_z_work_mm')),
                    final_position_machine_m=convert.mm3_to_m(rec.get('final_position_machine_mm')))
            with self._lock:
                snap = self._last_snap
            fb.state = state
            fb.elapsed_s = time.monotonic() - t0
            fb.current_line = int(((snap or {}).get('program') or {}).get('current_line') or 0)
            gh.publish_feedback(fb)
            time.sleep(period)
        return self._finish(gh, result, 'BRIDGE_ERROR', 'ROS shutdown during run')

    def destroy_node(self):
        self._stop.set()
        self._poll_thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CncBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
