"""batch: run a batch of jobs through the real cell and produce JSON + Markdown reports from EXECUTED runs.

  ros2 run cell_tools batch                         # default mix (all six mandatory faults + nominal + repeats)
  ros2 run cell_tools batch --mix nominal,door_jam_1,tool_wear --repeat 2
  ros2 run cell_tools batch --jobs 5 --mix nominal  # 5 nominal jobs

The cell itself detects, recovers and escalates. Where a HUMAN is required (approval, re-approval, clearing
the cell, releasing the e-stop button, resetting a safe stop, replacing a worn tool) this harness acts as a
SIMULATED OPERATOR and records every such intervention; those faults count as ESCALATED, not as
automatically recovered. Nothing in the report is estimated: it is computed from job-manager records.
"""
import argparse
import json
import os
import statistics
import time

from cell_tools import jm

DEFAULT_MIX = ['nominal', 'door_jam_1', 'nav_block_1', 'program_abort', 'nominal', 'estop', 'probe_miss',
               'door_jam_3', 'tool_wear', 'nominal', 'measurement_bias', 'measurement_invalid',
               'nav_block_persistent', 'tool_wear', 'tool_wear']
AUTO_RECOVERY = {'door_recovered': 'door_jam', 'navigation_recovered': 'navigation_failed'}
SECONDARY = {'make_safe_incomplete', 'return_home_failed', 'reset_refused'}


class Operator:
    """SIMULATED OPERATOR: performs the human actions the cell asks for, and logs each one."""

    def __init__(self, log):
        self.log = log
        self.last = {}

    def _do(self, what, fn, *args, min_gap=6.0):
        now = time.monotonic()
        if now - self.last.get(what, 0) < min_gap:
            return False
        self.last[what] = now
        try:
            fn(*args)
            self.log.append({'ts': time.time(), 'action': what})
            print(f'      [simulated operator] {what}', flush=True)
        except jm.JobManagerError as e:
            print(f'      [simulated operator] {what} FAILED: {e}', flush=True)
        return True

    def handle(self, job, cell):
        st, need = cell.get('orchestrator'), cell.get('needs_operator') or ''
        if st == 'SAFE_STOP':
            if (cell.get('cnc') or {}).get('estop'):
                self._do('release_estop_button', jm.operator, 'release_estop_button', 'batch-operator')
            fb = (job or {}).get('feedback') or {}
            if fb.get('escalate') and ('in a row' in fb.get('reason', '') or 'replace tool' in fb.get('reason', '')):
                self._do('replace_tool', jm.operator, 'replace_tool', 'batch-operator', min_gap=60)
            self._do('reset_safe_stop', jm.operator, 'reset_safe_stop', 'batch-operator')
        elif 'operator must clear' in need:
            self._do('clear_cell', jm.operator, 'clear_cell', 'batch-operator', min_gap=30.0)
        if job and job['status'] == 'NEEDS_REAPPROVAL' and st != 'SAFE_STOP':
            self._do(f"reapprove {job['id']}", jm.act, job['id'], 'approve', 'batch-operator')


def run_job(preset, idx, op, timeout):
    t_sub = time.time()
    j = jm.submit(f'batch-{idx:02d}-{preset}', jm.PRESETS[preset])
    jid = j['id']
    print(f'[{idx:02d}] {jid} {preset}', flush=True)
    t0 = time.monotonic()
    approved = False
    while time.monotonic() - t0 < timeout:
        j, c = jm.job(jid), jm.cell()
        if j['status'] == 'AWAITING_APPROVAL' and not approved:
            jm.act(jid, 'approve', operator='batch-operator')       # SIMULATED human approval
            op.log.append({'ts': time.time(), 'action': f'approve {jid}'})
            approved = True
        op.handle(j, c)
        if j['status'] in ('COMPLETED', 'FAILED', 'INVALID', 'REJECTED', 'CANCELLED') and \
                c.get('orchestrator') == 'IDLE' and not c.get('needs_operator'):
            break
        time.sleep(1.0)
    else:
        print(f'      TIMEOUT after {timeout} s (status {j["status"]})', flush=True)
    j = jm.job(jid)
    j['_preset'], j['_wall_s'] = preset, round(time.time() - t_sub, 1)
    print(f"      -> {j['status']} {j['result']} cycle={j['metrics'].get('cycle_s')} "
          f"faults={len(j['faults'])} recoveries={len(j['recoveries'])}", flush=True)
    return j


def analyse(jobs, op_log, started, ended):
    rows, fault_incidents, auto_rec, escalated, auto_rec_times, human_rec_times = [], 0, 0, 0, [], []
    for j in jobs:
        ev = j['events']
        faults = [e for e in ev if e['kind'] == 'fault' and e['event'] not in SECONDARY
                  and not (e['event'] == 'job_fault' and e['data'].get('code') in ('DOOR_JAM', 'NAVIGATION_FAILED'))]
        rec = [e for e in ev if e['kind'] == 'recovery' and e['event'] in AUTO_RECOVERY]
        esc = [e for e in ev if (e['event'] == 'job_fault') or e['event'] == 'safe_stop']
        for r in rec:
            first = next((e for e in ev if e['event'] == AUTO_RECOVERY[r['event']]), None)
            if first:
                auto_rec_times.append(r['ts'] - first['ts'])
        for f in [e for e in ev if e['event'] in ('job_fault', 'safe_stop')]:
            back = next((e for e in ev if e['ts'] > f['ts'] and e['event'] in ('re_approved', 'safe_stop_reset',
                                                                               'cell_cleared')), None)
            if back:
                human_rec_times.append(back['ts'] - f['ts'])
        fault_incidents += len(faults)
        auto_rec += len(rec)
        escalated += len(esc)
        ins = j.get('inspection') or {}
        rows.append({'job_id': j['id'], 'preset': j['_preset'], 'sim_faults': j['sim_faults'], 'status': j['status'],
                     'result': j['result'], 'cycle_s': j['metrics'].get('cycle_s'),
                     'machining_s': j['metrics'].get('machining_s'), 'amr_travel_s': j['metrics'].get('amr_travel_s'),
                     'inspection_s': j['metrics'].get('inspection_s'), 'wall_s': j['_wall_s'],
                     'fault_incidents': len(faults), 'auto_recovered': len(rec), 'escalated': len(esc),
                     'inspected': bool(ins), 'inspection_valid': ins.get('valid'), 'passed': ins.get('passed'),
                     'feedback': j.get('feedback'),
                     'fault_events': [f"{e['event']}{':' + e['data']['code'] if 'code' in e['data'] else ''}" for e in faults]})
    completed = [r for r in rows if r['status'] == 'COMPLETED']
    inspected = [r for r in rows if r['inspected']]
    cyc = [r['cycle_s'] for r in completed if r['cycle_s']]
    nominal_cyc = [r['cycle_s'] for r in completed if r['cycle_s'] and r['fault_incidents'] == 0]

    def avg(v):
        return round(statistics.mean(v), 1) if v else None
    return {
        'generated': time.strftime('%Y-%m-%d %H:%M:%S'), 'batch_started': started, 'batch_ended': ended,
        'batch_duration_s': round(ended - started, 1),
        'metrics': {
            'jobs_submitted': len(rows), 'jobs_completed': len(completed),
            'jobs_failed': len([r for r in rows if r['status'] != 'COMPLETED']),
            'parts_accepted': len([r for r in rows if r['result'] == 'ACCEPTED']),
            'parts_rejected': len([r for r in rows if r['result'] == 'REJECTED_PART']),
            'total_fault_incidents': fault_incidents, 'auto_recovered_faults': auto_rec,
            'escalated_faults': escalated,
            'operator_interventions': len([a for a in op_log if not a['action'].startswith('approve ')]),
            'avg_cycle_time_s_completed': avg(cyc), 'avg_cycle_time_s_fault_free': avg(nominal_cyc),
            'avg_machining_s': avg([r['machining_s'] for r in completed if r['machining_s']]),
            'avg_amr_travel_s': avg([r['amr_travel_s'] for r in completed if r['amr_travel_s']]),
            'avg_inspection_s': avg([r['inspection_s'] for r in completed if r['inspection_s']]),
            'avg_auto_recovery_time_s': avg(auto_rec_times),
            'avg_escalation_to_recovery_s': avg(human_rec_times),
            'pass_rate_of_inspected': round(sum(1 for r in inspected if r['passed']) / len(inspected), 3) if inspected else None,
        },
        'definitions': {
            'fault incident': 'fault event logged by the orchestrator (each door-jam / navigation attempt counts; '
                              'the job-level DOOR_JAM / NAVIGATION_FAILED summary does not double count)',
            'auto_recovered': 'door_recovered / navigation_recovered events: the cell recovered without a human',
            'escalated': 'job_fault + safe_stop events: a human (here the SIMULATED operator) had to act',
            'avg_auto_recovery_time_s': 'first fault event of the kind -> its recovered event, same job',
            'avg_escalation_to_recovery_s': 'job_fault/safe_stop -> re_approved/safe_stop_reset/cell_cleared '
                                           '(includes the simulated operator reaction, ~1-6 s)',
            'pass_rate_of_inspected': 'inspection passed / parts that reached inspection',
        },
        'jobs': rows, 'operator_log': op_log,
    }


def markdown(rep):
    m = rep['metrics']
    out = [f"# CNC demo batch report ({rep['generated']})", '',
           'Produced by `ros2 run cell_tools batch` from **executed runs** of the real stack (LinuxCNC + gateway + '
           'ROS 2 + Gazebo + Nav2). Faults were injected through `sim_faults` (simulation only); human actions '
           'were performed by the labelled *simulated operator*.', '',
           f"Batch duration: {rep['batch_duration_s']} s", '', '## Metrics', '', '| Metric | Value |', '|---|---|']
    out += [f'| {k} | {v} |' for k, v in m.items()]
    out += ['', '## Jobs', '',
            '| # | Job | Scenario | Status | Result | Cycle s | Machining s | Faults | Auto-recovered | Escalated | Inspection | Feedback |',
            '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for i, r in enumerate(rep['jobs'], 1):
        insp = '' if not r['inspected'] else ('INVALID' if not r['inspection_valid'] else ('pass' if r['passed'] else 'FAIL'))
        fb = r['feedback'] or {}
        fbs = f"{fb.get('decision', '')}{' ΔR ' + str(fb.get('radius_correction_mm')) if fb.get('correction_applied') else ''}"
        out.append(f"| {i} | {r['job_id']} | {r['preset']} | {r['status']} | {r['result']} | {r['cycle_s'] or ''} | "
                   f"{r['machining_s'] or ''} | {r['fault_incidents']} ({', '.join(r['fault_events'])}) | "
                   f"{r['auto_recovered']} | {r['escalated']} | {insp} | {fbs} |")
    out += ['', '## Definitions', ''] + [f'- **{k}**: {v}' for k, v in rep['definitions'].items()]
    out += ['', '## Simulated operator actions', ''] + \
           [f"- {time.strftime('%H:%M:%S', time.localtime(a['ts']))} {a['action']}" for a in rep['operator_log']]
    return '\n'.join(out) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(prog='batch', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mix', help=f"comma-separated presets (default: {','.join(DEFAULT_MIX)})")
    ap.add_argument('--repeat', type=int, default=1, help='repeat the mix N times')
    ap.add_argument('--jobs', type=int, help='cycle the mix until N jobs')
    ap.add_argument('--timeout', type=float, default=900.0, help='per-job timeout (s)')
    ap.add_argument('--out', default=os.path.join(os.environ.get('CNC_DEMO', '/root/cnc_demo'), 'reports'))
    a = ap.parse_args(argv)
    mix = a.mix.split(',') if a.mix else DEFAULT_MIX
    bad = [p for p in mix if p not in jm.PRESETS]
    if bad:
        raise SystemExit(f'unknown presets {bad}; see: ros2 run cell_tools cellctl presets')
    plan = (mix * (a.jobs // len(mix) + 1))[:a.jobs] if a.jobs else mix * a.repeat
    c = jm.cell()
    if c.get('orchestrator') != 'IDLE':
        raise SystemExit(f"cell not IDLE ({c.get('orchestrator')}: {c.get('needs_operator')}); fix that first")
    op_log = []
    op = Operator(op_log)
    jm.operator('replace_tool', 'batch-operator')        # known start: new T1, nominal radius, counters reset
    op_log.append({'ts': time.time(), 'action': 'replace_tool (batch start)'})
    time.sleep(3)
    started = time.time()
    done = [run_job(p, i + 1, op, a.timeout) for i, p in enumerate(plan)]
    rep = analyse(done, op_log, started, time.time())
    os.makedirs(a.out, exist_ok=True)
    stem = os.path.join(a.out, time.strftime('batch_%Y%m%d_%H%M%S'))
    with open(stem + '.json', 'w') as f:
        json.dump(rep, f, indent=1)
    with open(stem + '.md', 'w') as f:
        f.write(markdown(rep))
    print(json.dumps(rep['metrics'], indent=1))
    print(f'reports: {stem}.json  {stem}.md')


if __name__ == '__main__':
    main()
