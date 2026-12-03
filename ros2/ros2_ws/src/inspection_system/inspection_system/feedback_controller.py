"""feedback_controller: bounded cutter-radius correction (the ONE correction strategy, D-030).

Model: outside-profile boss width = nominal + 2*(R_table - R_true). A consistent width AND length
deviation delta is attributed to the cutter radius: R_new = R_table - delta/2 (G10 L1 R via cnc_bridge,
read back). Not touched: work offsets (localization's job), tool length, any other parameter.
Rules (spec J): pass -> accept (a consistent width/length deviation outside the deadband is still corrected,
bounded); out of tolerance ->
reject + bounded correction; large deviation -> SAFE_STOP; repeated rejects / invalid -> escalate;
invalid inspection -> never corrects. Every decision is logged.
"""
import json
import os
import threading
import time

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from cell_interfaces.srv import EvaluateFeedback
from cnc_interfaces.msg import ControllerStatus
from cnc_interfaces.srv import SetToolOffset
from std_srvs.srv import Trigger


def wait(fut, timeout):
    ev = threading.Event()
    fut.add_done_callback(lambda _f: ev.set())
    return fut.result() if ev.wait(timeout) else None


def decide(report, r_table_mm, state, cfg):
    """Pure decision function (unit-tested). Returns (decision dict, new state)."""
    st = dict(state)
    d = {'decision': 'REJECT', 'part_accepted': False, 'correction_mm': 0.0, 'escalate': False, 'reason': ''}
    if not report.get('valid'):
        st['consecutive_invalid'] = st.get('consecutive_invalid', 0) + 1
        d['reason'] = f"invalid inspection ({report.get('invalid_reason')}): part quarantined, no correction"
        if st['consecutive_invalid'] >= cfg['max_consecutive_invalid']:
            d.update(decision='SAFE_STOP', escalate=True,
                     reason=d['reason'] + f"; {st['consecutive_invalid']} invalid inspections in a row")
        return d, st
    st['consecutive_invalid'] = 0
    feats = {f['feature']: f for f in report['features']}
    dw, dl = feats['width_x_mm']['deviation'], feats['length_y_mm']['deviation']
    delta = (dw + dl) / 2.0
    consistent = abs(dw - dl) <= cfg['consistency_mm']
    worst = max(abs(f['deviation']) for f in report['features'])
    if max(abs(dw), abs(dl)) > cfg['large_deviation_mm'] or worst > cfg['large_deviation_mm']:
        st['consecutive_rejects'] = st.get('consecutive_rejects', 0) + 1
        d.update(decision='SAFE_STOP', escalate=True,
                 reason=f'large deviation (width {dw:+.3f}, length {dl:+.3f}, worst {worst:.3f} mm > '
                        f"{cfg['large_deviation_mm']}): stop, no automatic correction")
        return d, st
    corr = 0.0
    if consistent and abs(delta) > cfg['deadband_mm']:
        corr = max(-cfg['max_step_mm'], min(cfg['max_step_mm'], -delta / 2.0))
        new_r = r_table_mm + corr
        if abs(new_r - cfg['nominal_radius_mm']) > cfg['max_cumulative_mm']:
            corr = 0.0
            d['escalate'] = True
            d['reason'] = f"cumulative radius correction would exceed {cfg['max_cumulative_mm']} mm: replace tool; "
    if report['passed']:
        st['consecutive_rejects'] = 0
        d.update(decision='ACCEPT', part_accepted=True)
        d['reason'] += f'in tolerance (delta {delta:+.4f} mm)'
    else:
        st['consecutive_rejects'] = st.get('consecutive_rejects', 0) + 1
        why = [f"{f['feature']} {f['deviation']:+.3f}" for f in report['features'] if not f['pass']]
        d['reason'] += f"out of tolerance: {', '.join(why)}"
        if not consistent:
            d['reason'] += ' (width/length disagree: not a radius error, no correction)'
        if st['consecutive_rejects'] >= cfg['max_consecutive_rejects']:
            d.update(decision='SAFE_STOP', escalate=True)
            d['reason'] += f"; {st['consecutive_rejects']} rejects in a row"
    if d['escalate'] and d['decision'] == 'ACCEPT':
        pass   # part is fine; escalation still raised for the operator
    d['correction_mm'] = corr
    return d, st


class FeedbackController(Node):
    def __init__(self, _layout=None):
        super().__init__('feedback_controller')
        p = self.declare_parameter
        self.tool = int(p('tool', 1).value)
        self.cfg = {k: float(p(k, v).value) for k, v in (
            ('nominal_radius_mm', 3.0), ('deadband_mm', 0.02), ('max_step_mm', 0.03), ('max_cumulative_mm', 0.15),
            ('large_deviation_mm', 0.25), ('consistency_mm', 0.03))}
        self.cfg['max_consecutive_rejects'] = int(p('max_consecutive_rejects', 2).value)
        self.cfg['max_consecutive_invalid'] = int(p('max_consecutive_invalid', 2).value)
        self.state_file = p('state_file', '/root/cnc_demo/run/feedback_state.json').value
        self.log_file = p('log_file', '/root/cnc_demo/logs/corrections.jsonl').value
        self.state = json.load(open(self.state_file)) if os.path.exists(self.state_file) else {}
        self.status = None
        cb = ReentrantCallbackGroup()
        self.create_subscription(ControllerStatus, '/cnc/status', lambda m: setattr(self, 'status', m), 10)
        self.cli = self.create_client(SetToolOffset, '/cnc/set_tool_offset', callback_group=cb)
        self.create_service(EvaluateFeedback, '/inspection/evaluate_feedback', self._srv, callback_group=cb)
        self.create_service(Trigger, '/inspection/reset_feedback', self._srv_reset, callback_group=cb)
        self.create_service(Trigger, '/inspection/tool_replaced', self._srv_tool_replaced, callback_group=cb)

    def _r_table_mm(self):
        s = self.status
        if s is None or self.tool not in s.tool_ids:
            return None
        return s.tool_radius_m[list(s.tool_ids).index(self.tool)] * 1000.0

    def _log(self, rec):
        os.makedirs(os.path.dirname(self.log_file), exist_ok=True)
        with open(self.log_file, 'a') as f:
            f.write(json.dumps(rec) + '\n')

    def _save(self):
        with open(self.state_file, 'w') as f:
            json.dump(self.state, f)

    def _srv_reset(self, _req, res):
        """Operator acknowledged an escalation: clear the consecutive counters (not the tool table)."""
        old, self.state = self.state, {}
        self._save()
        self._log({'ts': time.time(), 'event': 'feedback_counters_reset', 'previous': old})
        res.success, res.message = True, f'counters reset (were {old})'
        return res

    def _srv_tool_replaced(self, _req, res):
        """Operator fitted a new T1: write the NOMINAL radius to LinuxCNC (read back) and reset counters."""
        nom = self.cfg['nominal_radius_mm']
        r = wait(self.cli.call_async(SetToolOffset.Request(tool=self.tool, set_radius=True, radius_m=nom / 1000.0)), 15.0) \
            if self.cli.wait_for_service(timeout_sec=3.0) else None
        res.success = bool(r and r.success and abs(r.radius_m * 1000 - nom) < 1e-4)
        if res.success:
            self.state = {}
            self._save()
        res.message = f'T{self.tool} radius set to nominal {nom} mm: {r.message if r else "bridge timeout"}'
        self._log({'ts': time.time(), 'event': 'tool_replaced', 'ok': res.success, 'message': res.message})
        return res

    def _srv(self, req, res):
        r_table = self._r_table_mm()
        if r_table is None:
            res.decision, res.escalate, res.reason = 'SAFE_STOP', True, f'T{self.tool} radius unknown (no controller status)'
            return res
        report = json.loads(req.report_json)
        d, self.state = decide(report, r_table, self.state, self.cfg)
        applied, new_r = False, r_table
        if d['correction_mm'] != 0.0 and d['decision'] != 'SAFE_STOP':
            target = r_table + d['correction_mm']
            r = wait(self.cli.call_async(SetToolOffset.Request(tool=self.tool, set_radius=True,
                                                               radius_m=target / 1000.0)), 15.0) \
                if self.cli.wait_for_service(timeout_sec=3.0) else None
            if r is not None and r.success and abs(r.radius_m * 1000 - target) < 1e-4:
                applied, new_r = True, r.radius_m * 1000
            else:
                d.update(decision='SAFE_STOP', escalate=True,
                         reason=d['reason'] + f"; correction write FAILED ({r.code if r else 'timeout'})")
        self._save()
        rec = {'ts': time.time(), 'job_id': req.job_id, 'part_id': report.get('part_id'), 'tool': self.tool,
               'decision': d['decision'], 'radius_before_mm': round(r_table, 4), 'radius_after_mm': round(new_r, 4),
               'correction_mm': round(d['correction_mm'] if applied else 0.0, 4), 'applied': applied,
               'escalate': d['escalate'], 'reason': d['reason'], 'state': self.state}
        self._log(rec)
        self.get_logger().info(f"feedback {req.job_id}: {d['decision']} corr={rec['correction_mm']:+.4f} mm "
                               f"R {r_table:.4f}->{new_r:.4f}: {d['reason']}")
        res.decision, res.part_accepted = d['decision'], d['part_accepted'] and d['decision'] != 'SAFE_STOP'
        res.correction_applied = applied
        res.radius_correction_m = (new_r - r_table) / 1000.0
        res.new_radius_m = new_r / 1000.0
        res.escalate, res.reason = d['escalate'], d['reason']
        return res
