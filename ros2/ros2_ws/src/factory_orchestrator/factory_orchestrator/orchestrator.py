"""factory_orchestrator: THE cell workflow state machine (the only place that sequences the cell).

Subsystems expose capabilities (actions/services) and report results; this node owns sequencing,
state transitions, timeouts, bounded retries, fault escalation, job completion and logging.
Job source and human approval: job_manager (HTTP).
"""
import enum
import json
import os
import re
import threading
import time

import rclpy
import requests
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from cell_interfaces.action import Dock, Inspect, NavigateToStation, TransferPart, Undock
from cell_interfaces.msg import AmrState
from cell_interfaces.srv import ApplyWorkOffset, EvaluateFeedback
from cnc_interfaces.action import RunProgram
from cnc_interfaces.msg import ControllerStatus, IoState, ProgramState
from cnc_interfaces.srv import SetDigitalOutput, ValidateProgram

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class S(str, enum.Enum):
    IDLE = 'IDLE'
    JOB_RECEIVED = 'JOB_RECEIVED'
    VALIDATING = 'VALIDATING'
    AWAITING_APPROVAL = 'AWAITING_APPROVAL'
    APPROVED = 'APPROVED'
    FETCHING_STOCK = 'FETCHING_STOCK'
    NAVIGATING_TO_CNC = 'NAVIGATING_TO_CNC'
    DOCKING = 'DOCKING'
    LOADING = 'LOADING'
    LOCALIZING = 'LOCALIZING'
    PROBING = 'PROBING'
    MACHINING = 'MACHINING'
    COLLECTING = 'COLLECTING'
    NAVIGATING_TO_INSPECTION = 'NAVIGATING_TO_INSPECTION'
    INSPECTING = 'INSPECTING'
    FEEDBACK = 'FEEDBACK'
    DELIVERING = 'DELIVERING'
    COMPLETED = 'COMPLETED'
    FAULT = 'FAULT'
    SAFE_STOP = 'SAFE_STOP'


FLOW = [S.APPROVED, S.FETCHING_STOCK, S.NAVIGATING_TO_CNC, S.DOCKING, S.LOADING, S.LOCALIZING, S.PROBING,
        S.MACHINING, S.COLLECTING, S.NAVIGATING_TO_INSPECTION, S.INSPECTING, S.FEEDBACK, S.DELIVERING, S.COMPLETED]
PASSIVE = {S.IDLE, S.SAFE_STOP}
ALLOWED = {S.IDLE: {S.JOB_RECEIVED, S.APPROVED, S.SAFE_STOP},
           S.JOB_RECEIVED: {S.VALIDATING},
           S.VALIDATING: {S.AWAITING_APPROVAL, S.IDLE},
           S.AWAITING_APPROVAL: {S.APPROVED, S.IDLE},
           S.COMPLETED: {S.IDLE, S.SAFE_STOP},
           S.FAULT: {S.IDLE, S.MACHINING, S.SAFE_STOP},
           S.SAFE_STOP: {S.IDLE, S.FAULT}}
for a, b in zip(FLOW, FLOW[1:]):
    ALLOWED.setdefault(a, set()).add(b)
for st in S:
    if st not in PASSIVE:
        ALLOWED.setdefault(st, set()).update({S.FAULT, S.SAFE_STOP})


class CellFault(Exception):
    def __init__(self, code, detail, needs='operator_clear', data=None):
        super().__init__(f'{code}: {detail}')
        self.code, self.detail, self.needs, self.data = code, detail, needs, data or {}


class SafeStop(Exception):
    pass


def wait_fut(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    return fut.result() if ev.wait(timeout) else None


class Orchestrator(Node):
    def __init__(self):
        super().__init__('factory_orchestrator')
        p = self.declare_parameter
        self.jm = p('job_manager_url', 'http://127.0.0.1:8000').value.rstrip('/')
        self.log_dir = p('log_dir', '/root/cnc_demo/logs/jobs').value
        self.nav_attempts = int(p('nav_max_attempts', 3).value)
        self.nav_retry_delay = float(p('nav_retry_delay_s', 2.0).value)
        self.nav_timeout = float(p('nav_timeout_s', 60.0).value)
        self.door_attempts = int(p('door_max_attempts', 3).value)
        self.machining_timeout = float(p('machining_timeout_s', 300.0).value)
        self.cell_program_timeout = float(p('cell_program_timeout_s', 60.0).value)
        self.action_margin = float(p('action_timeout_margin_s', 30.0).value)
        self.poll_s = float(p('poll_period_s', 1.0).value)

        self.state = S.IDLE
        self.job = None
        self.resume_at = None
        self.part_at = None            # orchestrator's belief: amr | fixture | inspection | None
        self.metrics = {}
        self.cnc = None
        self.amr = None
        self.prog = None
        self.estop_evt = threading.Event()
        self.safe_reason = ''
        self.needs_operator = ''
        self.http = requests.Session()
        cb = ReentrantCallbackGroup()
        self.create_subscription(ControllerStatus, '/cnc/status', self._on_cnc, 10, callback_group=cb)
        self.io = None
        self.create_subscription(IoState, '/cnc/io_state', lambda m: setattr(self, 'io', m), 10, callback_group=cb)
        self.create_subscription(AmrState, '/amr/state', lambda m: setattr(self, 'amr', m), 10, callback_group=cb)
        self.create_subscription(ProgramState, '/cnc/program_state', lambda m: setattr(self, 'prog', m), 10,
                                 callback_group=cb)
        self.plan_pub = self.create_publisher(String, '/sim/fault_plan', LATCHED)
        self.state_pub = self.create_publisher(String, '/cell/state', 10)
        A = lambda t, n: ActionClient(self, t, n, callback_group=cb)  # noqa: E731
        self.a_run, self.a_nav, self.a_dock = A(RunProgram, '/cnc/run_program'), A(NavigateToStation, '/amr/navigate_to_station'), A(Dock, '/amr/dock')
        self.a_undock, self.a_xfer, self.a_insp = A(Undock, '/amr/undock'), A(TransferPart, '/amr/transfer_part'), A(Inspect, '/inspection/inspect')
        C = lambda t, n: self.create_client(t, n, callback_group=cb)  # noqa: E731
        self.c_validate, self.c_offset = C(ValidateProgram, '/cnc/validate_program'), C(ApplyWorkOffset, '/perception/apply_work_offset')
        self.c_feedback, self.c_output = C(EvaluateFeedback, '/inspection/evaluate_feedback'), C(SetDigitalOutput, '/cnc/set_output')
        self.c_enable, self.c_abort = C(Trigger, '/cnc/enable'), C(Trigger, '/cnc/abort')
        self.c_estop_btn, self.c_clear = C(SetBool, '/cnc/sim/set_ext_estop'), C(Trigger, '/sim/operator_clear')
        self.c_fb_reset, self.c_tool_new = C(Trigger, '/inspection/reset_feedback'), C(Trigger, '/inspection/tool_replaced')
        self.c_sim_tool = C(Trigger, '/sim/replace_tool')
        self.create_timer(1.0, self._publish_cell, callback_group=cb)
        self.worker = threading.Thread(target=self._main, name='workflow', daemon=True)
        self.worker.start()

    # ================================================================ plumbing
    def _on_cnc(self, m):
        self.cnc = m
        if m.estop or m.ext_estop_pressed:
            if not self.estop_evt.is_set():
                self.get_logger().error('E-STOP detected on /cnc/status')
            self.estop_evt.set()

    def jm_req(self, method, path, body=None, timeout=3.0):
        try:
            r = self.http.request(method, self.jm + path, json=body, timeout=timeout)
            if r.status_code >= 400:
                self.get_logger().warning(f'job_manager {method} {path}: HTTP {r.status_code} {r.text[:200]}')
                return None
            return r.json()
        except requests.RequestException as e:
            self.get_logger().warning(f'job_manager unreachable ({method} {path}): {e}', throttle_duration_sec=10.0)
            return None

    def log(self, kind, event, **data):
        """Structured JSON line per job + mirrored into the job manager (fault/recovery history)."""
        jid = self.job['id'] if self.job else 'cell'
        rec = {'ts': time.time(), 'job_id': jid, 'source': 'orchestrator', 'state': self.state.value,
               'kind': kind, 'event': event, 'data': data}
        os.makedirs(os.path.join(self.log_dir, jid), exist_ok=True)
        with open(os.path.join(self.log_dir, jid, 'events.jsonl'), 'a') as f:
            f.write(json.dumps(rec) + '\n')
        if self.job:
            self.jm_req('POST', f"/api/jobs/{jid}/event", {'kind': kind, 'event': event, 'data': data})
        msg = f'[{jid}] {kind}: {event} {json.dumps(data)[:300]}'
        if kind == 'fault':
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)

    def update_job(self, **kw):
        if self.job:
            self.job.update({k: v for k, v in kw.items() if k != 'metrics'})
            self.jm_req('POST', f"/api/jobs/{self.job['id']}/update", kw)

    def transition(self, new, reason=''):
        if new not in ALLOWED.get(self.state, set()):
            raise RuntimeError(f'illegal transition {self.state.value} -> {new.value}')
        old, self.state = self.state, new
        self.log('state', 'transition', frm=old.value, to=new.value, reason=reason)
        if self.job and new not in PASSIVE:
            self.update_job(step=new.value)
        self._publish_cell()

    def _cnc_summary(self):
        c = self.cnc
        if c is None:
            return {'connected': False}
        t1 = None
        if 1 in c.tool_ids:
            t1 = round(c.tool_radius_m[list(c.tool_ids).index(1)] * 1000, 4)
        return {'connected': c.connected, 'task_state': c.task_state, 'estop': c.estop or c.ext_estop_pressed,
                'interp_state': c.interp_state, 'position_mm': [v * 1000 for v in c.position_machine_m],
                'g54_mm': [v * 1000 for v in c.work_offset_m], 't1_radius_mm': t1,
                'program': self.prog.program if self.prog else '', 'run_state': self.prog.state if self.prog else ''}

    def _publish_cell(self):
        a = self.amr
        io = ''
        if self.io is not None:
            v = dict(zip(self.io.input_names, self.io.input_values))
            io = (f"door {'OPEN' if v.get('door_is_open') else 'closed' if v.get('door_is_closed') else 'moving'}, "
                  f"chuck {'clamped' if v.get('chuck_clamped') else 'released' if v.get('chuck_released') else 'moving'}, "
                  f"part {'present' if v.get('part_present') else 'absent'}")
        cell = {'orchestrator': self.state.value, 'job_id': self.job['id'] if self.job else None,
                'safe_stop': self.safe_reason if self.state == S.SAFE_STOP else '',
                'needs_operator': self.needs_operator, 'cnc': self._cnc_summary(), 'part_at': self.part_at,
                'amr': {'state': a.state, 'target': a.target, 'docked_at': a.docked_at, 'x': a.x, 'y': a.y} if a else {}}
        cell['cnc']['io'] = io
        self.state_pub.publish(String(data=json.dumps(cell)))
        self.jm_req('POST', '/api/cell', cell, timeout=1.0)

    # ---------------------------------------------------------- ROS calls
    def check_estop(self):
        if self.estop_evt.is_set():
            raise SafeStop('E-stop active (controller reports ESTOP / external button)')

    def action(self, client, goal, timeout, what):
        """Run one action goal with timeout and e-stop supervision. Returns (status, result)."""
        self.check_estop()
        if not client.wait_for_server(timeout_sec=5.0):
            raise CellFault('CAPABILITY_UNAVAILABLE', f'{what}: action server not available')
        gh = wait_fut(client.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            raise CellFault('GOAL_REJECTED', f'{what}: goal rejected')
        rf = gh.get_result_async()
        t0 = time.monotonic()
        while not rf.done():
            if self.estop_evt.is_set():
                wait_fut(gh.cancel_goal_async(), 5.0)
                raise SafeStop(f'E-stop during {what}')
            if time.monotonic() - t0 > timeout:
                wait_fut(gh.cancel_goal_async(), 5.0)
                raise CellFault('ACTION_TIMEOUT', f'{what}: no result within {timeout:.0f} s')
            time.sleep(0.05)
        r = rf.result()
        return r.status, r.result, time.monotonic() - t0

    def call(self, client, req, timeout, what):
        if not client.wait_for_service(timeout_sec=5.0):
            raise CellFault('CAPABILITY_UNAVAILABLE', f'{what}: service not available')
        r = wait_fut(client.call_async(req), timeout)
        if r is None:
            raise CellFault('SERVICE_TIMEOUT', f'{what}: no response within {timeout} s')
        return r

    def amr_travel(self, dt):
        self.metrics['amr_travel_s'] = self.metrics.get('amr_travel_s', 0.0) + dt

    def nav_to(self, station):
        failures = 0
        for attempt in range(1, self.nav_attempts + 1):
            st, r, dt = self.action(self.a_nav, NavigateToStation.Goal(station=station, timeout_s=self.nav_timeout),
                                    self.nav_timeout + self.action_margin, f'navigate to {station}')
            self.amr_travel(dt)
            if r.success:
                if failures:
                    self.log('recovery', 'navigation_recovered', station=station, attempts=attempt)
                    self.metrics['recovered_faults'] = self.metrics.get('recovered_faults', 0) + 1
                return
            failures += 1
            self.log('fault', 'navigation_failed', station=station, attempt=attempt, code=r.code, message=r.message)
            self.metrics['faults'] = self.metrics.get('faults', 0) + 1
            if attempt < self.nav_attempts:
                self.log('recovery', 'navigation_retry', station=station, next_attempt=attempt + 1,
                         delay_s=self.nav_retry_delay)
                time.sleep(self.nav_retry_delay)
        raise CellFault('NAVIGATION_FAILED', f'{station} unreachable after {self.nav_attempts} attempts')

    def dock(self, station):
        st, r, dt = self.action(self.a_dock, Dock.Goal(station=station), 60.0, f'dock at {station}')
        self.amr_travel(dt)
        if not r.success:
            raise CellFault('DOCKING_FAILED', f'{station}: {r.code} {r.message}')
        self.log('info', 'docked', station=station, position_error_mm=round(r.position_error_m * 1000, 1))

    def undock(self):
        st, r, dt = self.action(self.a_undock, Undock.Goal(), 60.0, 'undock')
        self.amr_travel(dt)
        if not r.success:
            raise CellFault('UNDOCKING_FAILED', f'{r.code} {r.message}')

    def transfer(self, src, dst):
        st, r, _ = self.action(self.a_xfer, TransferPart.Goal(from_location=src, to_location=dst), 60.0,
                               f'transfer {src}->{dst}')
        if not r.success:
            raise CellFault('TRANSFER_FAILED', f'{src}->{dst}: {r.code} {r.message}')
        self.part_at = dst if dst in ('amr', 'fixture', 'inspection') else None
        self.log('info', 'part_transferred', part_id=r.part_id, frm=src, to=dst)
        return r.part_id

    def run_program(self, program, timeout, what):
        st, r, dt = self.action(self.a_run, RunProgram.Goal(program=program, timeout_s=timeout),
                                timeout + self.action_margin, what)
        self.log('info', 'program_finished', program=program, state=r.state, fault_code=r.fault_code,
                 duration_s=round(r.duration_s, 2), errors=list(r.errors)[:3])
        if r.state == 'ESTOPPED':
            raise SafeStop(f'controller e-stopped during {program}')
        return r

    def run_cell_program(self, program):
        """Cell handshake programs: door jams get bounded retries (fresh open request each attempt)."""
        jams = 0
        for attempt in range(1, self.door_attempts + 1):
            r = self.run_program(program, self.cell_program_timeout, program)
            if r.state == 'COMPLETED':
                if jams:
                    self.log('recovery', 'door_recovered', program=program, attempts=attempt)
                    self.metrics['recovered_faults'] = self.metrics.get('recovered_faults', 0) + 1
                return r
            if r.fault_code in ('door_open_timeout', 'door_close_timeout'):
                jams += 1
                self.metrics['faults'] = self.metrics.get('faults', 0) + 1
                self.log('fault', 'door_jam', program=program, attempt=attempt, fault_code=r.fault_code,
                         detail='M66 timed out in LinuxCNC; program aborted itself')
                # safe state: withdraw the open request (program already stopped by its own abort)
                self.call(self.c_output, SetDigitalOutput.Request(name='door_open_req', value=False), 10.0, 'door off')
                if attempt < self.door_attempts:
                    self.log('recovery', 'door_retry', next_attempt=attempt + 1)
                    time.sleep(1.0)
                    continue
                raise CellFault('DOOR_JAM', f'door failed {jams} time(s); escalating to operator')
            raise CellFault('CELL_PROGRAM_FAILED', f'{program}: {r.state} {r.fault_code} {list(r.errors)[:2]}')
        raise CellFault('DOOR_JAM', 'retries exhausted')

    # ================================================================ steps
    def s_fetching_stock(self):
        self.nav_to('rack')
        self.dock('rack')
        pid = self.transfer('rack', 'amr')
        self.update_job(part_id=pid)
        self.undock()

    def s_navigating_to_cnc(self):
        self.nav_to('cnc')

    def s_docking(self):
        self.dock('cnc')

    def s_loading(self):
        self.run_cell_program('cell/load_prep.ngc')
        self.transfer('amr', 'fixture')
        self.run_cell_program('cell/secure_part.ngc')

    def s_localizing(self):
        time.sleep(1.0)        # let the camera produce an estimate of the newly seated part
        r = self.call(self.c_offset, ApplyWorkOffset.Request(source='camera'), 20.0, 'camera offset')
        if not r.success:
            raise CellFault('LOCALIZATION_FAILED', f'{r.code}: {r.message} (G54 NOT changed)')
        self.log('info', 'g54_from_camera', correction_mm=[round(v * 1000, 3) for v in r.correction_m],
                 g54_mm=[round(v * 1000, 3) for v in r.g54_after_m])

    def s_probing(self):
        r = self.run_program('cell/probe_part.ngc', self.cell_program_timeout, 'probe')
        if r.state != 'COMPLETED':
            raise CellFault('PROBE_FAILED', f'G38.2 cycle {r.state}: {list(r.errors)[:2]} (no offset applied)',
                            data={'errors': list(r.errors)})
        # The probe result comes from the probe_z status output (readable by every client); the
        # CNC_PROBE_Z message is only a fallback (a GUI may have consumed it, J-027).
        z = r.probe_z_work_m * 1000.0 if r.probe_z_valid else None
        for m in r.messages:
            mm = re.match(r'CNC_PROBE_Z=([-0-9.]+)', m)
            if z is None and mm:
                z = float(mm.group(1))
        if z is None:
            raise CellFault('PROBE_FAILED', 'probe program completed without a probe result')
        o = self.call(self.c_offset, ApplyWorkOffset.Request(source='probe', probed_z_work_m=z / 1000.0), 20.0,
                      'probe offset')
        if not o.success:
            raise CellFault('PROBE_FAILED', f'probe result rejected: {o.code} {o.message}')
        self.log('info', 'g54_from_probe', probed_z_mm=z, g54_mm=[round(v * 1000, 3) for v in o.g54_after_m])

    def s_machining(self):
        prog = self.job['program_path']
        r = self.run_program(prog, self.machining_timeout, 'machining')
        self.metrics['machining_s'] = round(r.duration_s, 2)
        if r.state == 'COMPLETED':
            return
        snap = self._cnc_summary()
        if r.state == 'ABORTED':
            raise CellFault('PROGRAM_ABORTED', f'LinuxCNC run aborted externally ({r.reason}); collection blocked',
                            needs='reapproval', data={'controller': snap, 'final_position_m': list(r.final_position_machine_m)})
        raise CellFault('PROGRAM_' + r.state, f'{r.fault_code} {list(r.errors)[:2]}', data={'controller': snap})

    def s_collecting(self):
        self.run_cell_program('cell/unload_prep.ngc')
        self.transfer('fixture', 'amr')
        self.run_cell_program('cell/close_door.ngc')
        self.undock()

    def s_navigating_to_inspection(self):
        self.nav_to('inspection')

    def s_inspecting(self):
        self.dock('inspection')
        self.transfer('amr', 'inspection')
        t0 = time.monotonic()
        st, r, _ = self.action(self.a_insp, Inspect.Goal(job_id=self.job['id']), 60.0, 'inspect')
        self.metrics['inspection_s'] = round(time.monotonic() - t0, 2)
        if not r.success:
            raise CellFault('INSPECTION_FAILED', f'{r.code}: {r.message}')
        self.report = json.loads(r.report_json)
        self.update_job(inspection=self.report)
        self.log('info', 'inspection', passed=r.passed, valid=r.valid, message=r.message)
        if not r.valid:
            self.metrics['faults'] = self.metrics.get('faults', 0) + 1
            self.log('fault', 'inspection_invalid', reason=self.report.get('invalid_reason'))
        elif not r.passed:
            self.metrics['faults'] = self.metrics.get('faults', 0) + 1
            self.log('fault', 'out_of_tolerance', features=[f for f in self.report['features'] if not f['pass']])
        self.transfer('inspection', 'amr')
        self.undock()

    def s_feedback(self):
        r = self.call(self.c_feedback, EvaluateFeedback.Request(job_id=self.job['id'], report_json=json.dumps(self.report)),
                      20.0, 'feedback')
        self.feedback = {'decision': r.decision, 'part_accepted': r.part_accepted,
                         'correction_applied': r.correction_applied,
                         'radius_correction_mm': round(r.radius_correction_m * 1000, 4),
                         'new_radius_mm': round(r.new_radius_m * 1000, 4), 'escalate': r.escalate, 'reason': r.reason}
        self.update_job(feedback=self.feedback)
        self.log('info', 'feedback_decision', **self.feedback)
        if r.correction_applied:
            self.log('recovery' if not r.part_accepted else 'info', 'tool_radius_corrected',
                     correction_mm=self.feedback['radius_correction_mm'], new_radius_mm=self.feedback['new_radius_mm'])

    def s_delivering(self):
        slot = 'output_accept' if self.feedback['part_accepted'] else 'output_reject'
        self.nav_to('output')
        self.dock('output')
        self.transfer('amr', slot)
        self.undock()
        self.nav_to('home')
        self.delivered_to = slot

    STEP = {S.FETCHING_STOCK: 's_fetching_stock', S.NAVIGATING_TO_CNC: 's_navigating_to_cnc', S.DOCKING: 's_docking',
            S.LOADING: 's_loading', S.LOCALIZING: 's_localizing', S.PROBING: 's_probing', S.MACHINING: 's_machining',
            S.COLLECTING: 's_collecting', S.NAVIGATING_TO_INSPECTION: 's_navigating_to_inspection',
            S.INSPECTING: 's_inspecting', S.FEEDBACK: 's_feedback', S.DELIVERING: 's_delivering'}

    # ============================================================ job runs
    def validate(self):
        self.transition(S.JOB_RECEIVED, 'new job')
        self.transition(S.VALIDATING)
        self.update_job(status='VALIDATING')
        try:
            r = self.call(self.c_validate, ValidateProgram.Request(name=self.job['id'], content=self.job['program_text']),
                          60.0, 'validate')
        except CellFault as e:
            r = None
            self.log('fault', 'validation_unavailable', detail=str(e))
        if r is None or not r.success:
            self.update_job(status='INVALID', validation={'valid': False, 'problems': [r.message if r else 'validation unavailable']})
            self.transition(S.IDLE, 'validation could not run')
            return
        details = json.loads(r.details_json) if r.details_json else {}
        val = {'valid': r.valid, 'problems': list(r.problems), 'interpreter': details.get('interpreter'),
               'joint_extents_mm': details.get('joint_extents_mm'), 'tools': details.get('tools'),
               'limit_violations': details.get('limit_violations')}
        self.log('info', 'validated', **val)
        if not r.valid:
            self.update_job(status='INVALID', validation=val, result='INVALID_PROGRAM')
            self.transition(S.IDLE, 'program invalid')
            return
        self.update_job(status='AWAITING_APPROVAL', validation=val, program_path=r.program)
        self.transition(S.AWAITING_APPROVAL, 'waiting for explicit human approval')
        while True:
            self.service_operator()
            if self.estop_evt.is_set():
                self.enter_safe_stop('E-stop while awaiting approval')
                return
            j = self.jm_req('GET', f"/api/jobs/{self.job['id']}")
            if j and j['status'] == 'APPROVED':
                self.job.update(j)
                self.log('human', 'approved', by=(j.get('approval') or {}).get('by'))
                return self.run_job(S.FETCHING_STOCK)
            if j and j['status'] in ('REJECTED', 'CANCELLED'):
                self.transition(S.IDLE, f"job {j['status'].lower()} by human")
                return
            time.sleep(self.poll_s)

    def preflight(self):
        if self.cnc is None or not self.cnc.connected:
            raise CellFault('CNC_NOT_CONNECTED', 'controller not connected', needs='none')
        if not (self.cnc.task_state == 'ON' and self.cnc.all_homed):
            r = self.call(self.c_enable, Trigger.Request(), 60.0, 'enable')
            if not r.success:
                raise CellFault('CNC_NOT_READY', r.message, needs='none')
        if self.amr is None:
            raise CellFault('AMR_UNAVAILABLE', 'no /amr/state', needs='none')

    def run_job(self, start):
        if self.state != S.APPROVED and start == S.FETCHING_STOCK:
            self.transition(S.APPROVED, 'approved by human')
        self.metrics = {'faults': 0, 'recovered_faults': 0}
        self.t_start = time.time()
        self.update_job(status='IN_PROGRESS')
        self.plan_pub.publish(String(data=json.dumps({'job_id': self.job['id'], 'machining_program': self.job['program_path'],
                                                      'faults': self.job.get('sim_faults') or {}})))
        if self.job.get('sim_faults'):
            self.log('info', 'sim_fault_plan_published', note='SIMULATION-ONLY fault injection', faults=self.job['sim_faults'])
        self.continue_from(start)

    def continue_from(self, start):
        try:
            if start == S.FETCHING_STOCK:
                self.preflight()
            i = FLOW.index(start)
            for st in FLOW[i:]:
                if st == S.COMPLETED:
                    break
                if self.state != st:
                    self.transition(st)
                getattr(self, self.STEP[st])()
            self.transition(S.COMPLETED)
            self.finish_job()
        except SafeStop as e:
            self.enter_safe_stop(str(e))
        except CellFault as e:
            self.enter_fault(e)
        except Exception as e:  # noqa: BLE001  (bug: never leave the cell in an undefined state)
            self.get_logger().error(f'orchestrator internal error: {type(e).__name__}: {e}')
            self.enter_fault(CellFault('INTERNAL_ERROR', f'{type(e).__name__}: {e}'))

    def finish_job(self):
        accepted = self.feedback['part_accepted']
        self.metrics['cycle_s'] = round(time.time() - self.t_start, 1)
        result = 'ACCEPTED' if accepted else 'REJECTED_PART'
        self.update_job(status='COMPLETED', result=result, metrics=self.metrics)
        self.log('info', 'job_completed', result=result, delivered_to=self.delivered_to, metrics=self.metrics)
        self.part_at = None
        if self.feedback['decision'] == 'SAFE_STOP' or self.feedback['escalate']:
            self.enter_safe_stop(f"feedback escalation: {self.feedback['reason']}")
            return
        self.job = None
        self.transition(S.IDLE, 'job done')

    # ========================================================== faults
    def make_safe(self):
        """Best effort: stop controller motion, withdraw door request."""
        try:
            if self.prog is not None and self.prog.state == 'RUNNING':
                self.call(self.c_abort, Trigger.Request(), 10.0, 'abort')
            if self.cnc is not None and self.cnc.connected and self.cnc.task_state == 'ON':
                self.call(self.c_output, SetDigitalOutput.Request(name='door_open_req', value=False), 10.0, 'door off')
                self.call(self.c_output, SetDigitalOutput.Request(name='cycle_active', value=False), 10.0, 'cycle off')
        except CellFault as e:
            self.log('fault', 'make_safe_incomplete', detail=str(e))

    def enter_fault(self, f):
        self.transition(S.FAULT, f.code)
        self.metrics['faults'] = self.metrics.get('faults', 0) + (0 if f.code in ('NAVIGATION_FAILED', 'DOOR_JAM') else 1)
        # one job-level fault event (per-attempt events such as door_jam / navigation_failed are separate)
        self.log('fault', 'job_fault', code=f.code, detail=f.detail, needs=f.needs,
                 step=self.job.get('step') if self.job else None, **f.data)
        self.make_safe()
        if f.needs == 'reapproval' and self.job:
            self.update_job(status='NEEDS_REAPPROVAL', result=f.code, metrics=self.metrics)
            self.needs_operator = f'{f.code}: re-approve or reject job {self.job["id"]}'
            while True:
                self.service_operator()
                if self.estop_evt.is_set():
                    return self.enter_safe_stop('E-stop while waiting for re-approval')
                j = self.jm_req('GET', f"/api/jobs/{self.job['id']}")
                if j and j['status'] == 'APPROVED':
                    self.needs_operator = ''
                    self.log('recovery', 're_approved', by=(j.get('approval') or {}).get('by'), resume=S.MACHINING.value)
                    self.metrics['recovered_faults'] = self.metrics.get('recovered_faults', 0) + 1
                    self.update_job(status='IN_PROGRESS')
                    return self.continue_from(S.MACHINING)
                if j and j['status'] in ('REJECTED', 'CANCELLED'):
                    self.log('human', 'job_rejected_after_fault')
                    break
                time.sleep(self.poll_s)
        if self.job:
            self.update_job(status='FAILED', result=f.code, metrics=self.metrics)
        self.wait_for_clear(f.code)

    def wait_for_clear(self, why):
        if self.part_at is None and (self.amr is None or not self.amr.docked_at):
            self.job = None
            self.needs_operator = ''
            if self.state != S.IDLE:
                self.transition(S.IDLE, f'{why}: nothing to clear')
            return
        self.needs_operator = f'{why}: operator must clear the cell (part at {self.part_at})'
        self.log('info', 'waiting_for_operator_clear', part_at=self.part_at)
        while True:
            cmds = self.service_operator(want={'clear_cell'})
            if 'clear_cell' in cmds:
                break
            if self.estop_evt.is_set() and self.state != S.SAFE_STOP:
                return self.enter_safe_stop('E-stop while waiting for operator')
            time.sleep(self.poll_s)
        self.clear_cell()

    def clear_cell(self):
        self.needs_operator = ''          # the request is being served: don't keep asking (batch J-030 note)
        self._publish_cell()
        r = self.call(self.c_clear, Trigger.Request(), 30.0, 'operator clear (sim)')
        self.log('human', 'cell_cleared', detail=r.message, note='SIM: operator manually removed the part')
        self.part_at = None
        try:
            if self.amr is not None and self.amr.docked_at:
                self.undock()
            st, r2, _ = self.action(self.a_nav, NavigateToStation.Goal(station='home', timeout_s=self.nav_timeout),
                                    self.nav_timeout + self.action_margin, 'return home')
            if not r2.success:
                self.log('fault', 'return_home_failed', code=r2.code)
        except (CellFault, SafeStop) as e:
            self.log('fault', 'return_home_failed', detail=str(e))
        self.job = None
        self.needs_operator = ''
        self.transition(S.IDLE, 'cell cleared by operator')

    def enter_safe_stop(self, reason):
        self.safe_reason = reason
        resume = self.state == S.MACHINING
        self.transition(S.SAFE_STOP, reason)
        if self.job:
            self.metrics['faults'] = self.metrics.get('faults', 0) + 1   # J-033: safe stops count as job faults
        self.log('fault', 'safe_stop', reason=reason, controller=self._cnc_summary())
        self.make_safe()
        if self.job and self.job.get('status') == 'IN_PROGRESS':
            if resume:
                self.update_job(status='NEEDS_REAPPROVAL', result='SAFE_STOP', metrics=self.metrics)
            else:
                self.update_job(status='FAILED', result='SAFE_STOP', metrics=self.metrics)
        self.needs_operator = 'SAFE STOP: release e-stop button (if pressed), then "Reset safe-stop"'
        while True:
            cmds = self.service_operator(want={'reset_safe_stop'})
            if 'reset_safe_stop' in cmds:
                if self.cnc is not None and self.cnc.ext_estop_pressed:
                    self.log('human', 'reset_refused', reason='external e-stop button still pressed')
                else:
                    r = self.call(self.c_enable, Trigger.Request(), 60.0, 'enable')
                    if r.success:
                        self.estop_evt.clear()
                        fb = self.call(self.c_fb_reset, Trigger.Request(), 10.0, 'reset feedback counters')
                        self.log('recovery', 'safe_stop_reset', detail=r.message, feedback=fb.message)
                        break
                    self.log('fault', 'reset_failed', detail=r.message)
            time.sleep(self.poll_s)
        self.safe_reason = ''
        if self.job and resume:
            self.transition(S.FAULT, 'awaiting re-approval after safe stop')
            return self.enter_fault_reapproval()
        self.wait_for_clear('SAFE_STOP')
        if self.state == S.SAFE_STOP:
            self.transition(S.IDLE, 'safe stop reset')

    def enter_fault_reapproval(self):
        # reuse the re-approval loop of enter_fault without re-logging the fault
        self.needs_operator = f're-approve or reject job {self.job["id"]} after safe stop'
        while True:
            self.service_operator()
            j = self.jm_req('GET', f"/api/jobs/{self.job['id']}")
            if j and j['status'] == 'APPROVED':
                self.needs_operator = ''
                self.log('recovery', 're_approved', resume=S.MACHINING.value)
                self.metrics['recovered_faults'] = self.metrics.get('recovered_faults', 0) + 1   # same rule as enter_fault
                self.update_job(status='IN_PROGRESS')
                return self.continue_from(S.MACHINING)
            if j and j['status'] in ('REJECTED', 'CANCELLED'):
                self.update_job(status='FAILED', result='SAFE_STOP')
                return self.wait_for_clear('SAFE_STOP')
            time.sleep(self.poll_s)

    def service_operator(self, want=frozenset()):
        """Execute operator commands that are always allowed; return the set of commands received."""
        got = set()
        for c in self.jm_req('GET', '/api/operator/commands') or []:
            cmd = c['command']
            got.add(cmd)
            self.log('human', f'operator_{cmd}', by=c.get('operator'))
            if cmd in ('press_estop_button', 'release_estop_button'):
                self.call(self.c_estop_btn, SetBool.Request(data=cmd == 'press_estop_button'), 10.0, 'sim e-stop button')
            elif cmd == 'replace_tool' and self.state in (S.IDLE, S.SAFE_STOP, S.FAULT):
                w = self.call(self.c_sim_tool, Trigger.Request(), 10.0, 'sim tool change')
                t = self.call(self.c_tool_new, Trigger.Request(), 20.0, 'tool table nominal')
                self.log('human', 'tool_replaced', world=w.message, controller=t.message, ok=t.success)
            elif cmd not in want:
                self.log('info', 'operator_command_ignored', command=cmd, state=self.state.value)
        return got

    # ================================================================ main
    def _main(self):
        time.sleep(3.0)
        self.log('info', 'orchestrator_started')
        while rclpy.ok():
            try:
                if self.estop_evt.is_set() and self.state == S.IDLE:
                    self.enter_safe_stop('E-stop while idle')
                    continue
                self.service_operator()
                j = self.jm_req('GET', '/api/orchestrator/next')
                if j:
                    self.job = j
                    if j['status'] == 'SUBMITTED':
                        self.validate()
                    elif j['status'] == 'APPROVED':
                        self.log('human', 'approved', by=(j.get('approval') or {}).get('by'))
                        self.run_job(S.FETCHING_STOCK)
                    if self.state == S.IDLE:
                        self.job = None
                time.sleep(self.poll_s)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'workflow loop error: {type(e).__name__}: {e}')
                time.sleep(2.0)


def main(args=None):
    rclpy.init(args=args)
    node = Orchestrator()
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
