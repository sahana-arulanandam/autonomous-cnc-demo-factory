"""END-TO-END tier: the whole cell (LinuxCNC + gateway + bridge + Gazebo + Nav2 + all nodes + job manager).

Driven only through the job manager HTTP API, like an operator. Faults are injected with the job's
SIMULATION-ONLY sim_faults; detection, recovery and escalation are the cell's own behaviour.
Tests are ORDERED (shared physical world, tool wear and feedback state carry over).
Prerequisite: everything running (svc.sh start all + LinuxCNC/gateway in trixie), cell IDLE.
"""
import json
import os
import time

import pytest
import requests

JM = 'http://127.0.0.1:8000'
GW = 'http://127.0.0.1:5200'
RESULTS = os.path.join(os.path.dirname(__file__), 'results')
TERMINAL = ('COMPLETED', 'FAILED', 'NEEDS_REAPPROVAL', 'INVALID', 'REJECTED', 'CANCELLED')


def jm(method, path, body=None):
    r = requests.request(method, JM + path, json=body, timeout=10)
    r.raise_for_status()
    return r.json()


def job(jid):
    return jm('GET', f'/api/jobs/{jid}')


def cell():
    return jm('GET', '/api/cell')


def op(cmd):
    return jm('POST', f'/api/operator/{cmd}', {'operator': 'e2e'})


def wait(pred, timeout, what, period=1.0):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        v = pred()
        if v:
            return v
        time.sleep(period)
    raise AssertionError(f'timeout ({timeout} s): {what}; cell={cell().get("orchestrator")} {cell().get("needs_operator")}')


def wait_job(jid, statuses, timeout=600):
    return wait(lambda: (lambda j: j if j['status'] in statuses else None)(job(jid)), timeout, f'{jid} -> {statuses}')


def wait_idle(timeout=180):
    wait(lambda: cell()['orchestrator'] == 'IDLE', timeout, 'cell IDLE')


def submit(name, faults=None, template='rect_boss_40x30'):
    return jm('POST', '/api/jobs', {'name': name, 'template': template, 'sim_faults': faults or {}})['id']


def approve(jid):
    return jm('POST', f'/api/jobs/{jid}/do/approve', {'operator': 'e2e'})


def run(name, faults=None, until=TERMINAL, timeout=600):
    wait_idle()
    jid = submit(name, faults)
    wait_job(jid, ('AWAITING_APPROVAL', 'INVALID'), 90)
    approve(jid)
    j = wait_job(jid, until, timeout)
    record(j)
    return j


def events(j, kind=None, name=None):
    return [e for e in j['events'] if (kind is None or e['kind'] == kind) and (name is None or e['event'] == name)]


def job_fault(j, code):
    return [e['data'] for e in events(j, 'fault', 'job_fault') if e['data'].get('code') == code]


def record(j):
    os.makedirs(RESULTS, exist_ok=True)
    keep = {k: j[k] for k in ('id', 'name', 'status', 'result', 'sim_faults', 'metrics', 'feedback', 'faults', 'recoveries')}
    keep['inspection_passed'] = (j.get('inspection') or {}).get('passed')
    with open(os.path.join(RESULTS, 'e2e_jobs.jsonl'), 'a') as f:
        f.write(json.dumps({'ts': time.time(), **keep}) + '\n')


@pytest.fixture(scope='module', autouse=True)
def cell_ready():
    c = cell()
    assert c['cnc'].get('connected'), 'LinuxCNC not connected'
    if c['orchestrator'] != 'IDLE':
        pytest.fail(f"cell not IDLE: {c['orchestrator']} {c['needs_operator']}")
    op('replace_tool')                 # known starting point: new T1, nominal radius, counters cleared
    time.sleep(3)


# ------------------------------------------------------------------ nominal
def test_01_nominal_job_completes_and_part_accepted():
    j = run('e2e-nominal')
    assert j['status'] == 'COMPLETED' and j['result'] == 'ACCEPTED', j['result']
    assert j['inspection']['valid'] and j['inspection']['passed']
    assert events(j, 'info', 'g54_from_camera') and events(j, 'info', 'g54_from_probe')
    assert j['metrics']['machining_s'] > 5 and j['metrics']['cycle_s'] > j['metrics']['machining_s']


def test_02_invalid_program_is_rejected_by_linuxcnc_validation():
    wait_idle()
    jid = submit('e2e-invalid', template='broken_g999')
    j = wait_job(jid, ('INVALID', 'AWAITING_APPROVAL'), 90)
    assert j['status'] == 'INVALID' and not j['validation']['valid']
    assert any('out of range' in p for p in j['validation']['problems']), j['validation']
    with pytest.raises(requests.HTTPError):
        approve(jid)                    # human cannot approve an invalid program


# --------------------------------------------------------------- 1 door jam
def test_03_door_jam_recovered_by_bounded_retry():
    j = run('e2e-door-jam-1', {'door_jam': 1})
    assert j['status'] == 'COMPLETED', j['result']
    jams = events(j, 'fault', 'door_jam')
    assert len(jams) == 1 and jams[0]['data']['fault_code'] == 'door_open_timeout'
    assert events(j, 'recovery', 'door_recovered')


def test_04_door_jam_escalates_after_retries():
    j = run('e2e-door-jam-3', {'door_jam': 3})
    assert j['status'] == 'FAILED' and j['result'] == 'DOOR_JAM'
    assert len(events(j, 'fault', 'door_jam')) == 3          # door_max_attempts = 3, never unbounded
    assert job_fault(j, 'DOOR_JAM')
    wait(lambda: 'clear' in cell()['needs_operator'], 15, 'operator clear requested')   # cell status posts at 1 Hz
    op('clear_cell')
    wait_idle()


# ------------------------------------------------------- 3 navigation failure
def test_05_navigation_failure_recovered_by_retry():
    j = run('e2e-nav-1', {'nav_block': {'station': 'cnc', 'count': 1}})
    assert j['status'] == 'COMPLETED', j['result']
    f = events(j, 'fault', 'navigation_failed')
    assert len(f) == 1 and f[0]['data']['station'] == 'cnc'
    assert events(j, 'recovery', 'navigation_recovered')


def test_06_navigation_failure_stops_job_after_limit():
    j = run('e2e-nav-9', {'nav_block': {'station': 'cnc', 'count': 9}})
    assert j['status'] == 'FAILED' and j['result'] == 'NAVIGATION_FAILED'
    assert len(events(j, 'fault', 'navigation_failed')) == 3   # nav_max_attempts
    assert job_fault(j, 'NAVIGATION_FAILED')
    op('clear_cell')
    wait_idle()


# ---------------------------------------------------------- 2 program abort
def test_07_program_abort_blocks_collection_and_needs_reapproval():
    j = run('e2e-abort', {'program_abort_at_s': 3.0}, until=('NEEDS_REAPPROVAL', 'FAILED', 'COMPLETED'))
    assert j['status'] == 'NEEDS_REAPPROVAL' and j['result'] == 'PROGRAM_ABORTED'
    f = job_fault(j, 'PROGRAM_ABORTED')[0]
    assert f['controller']['connected'] and 'final_position_m' in f        # controller state captured
    assert not any(e['data'].get('to') == 'COLLECTING' for e in events(j, 'state'))  # no collection
    approve(j['id'])
    j = wait_job(j['id'], ('COMPLETED', 'FAILED'), 600)
    record(j)
    assert j['status'] == 'COMPLETED', j['result']
    assert events(j, 'recovery', 're_approved')


# ---------------------------------------------------------- 4 emergency stop
def test_08_estop_enters_safe_stop_and_requires_reset_and_reapproval():
    wait_idle()
    jid = submit('e2e-estop', {'estop_at_s': 3.0})
    wait_job(jid, ('AWAITING_APPROVAL',), 90)
    approve(jid)
    wait(lambda: cell()['orchestrator'] == 'SAFE_STOP', 400, 'SAFE_STOP')
    # no new motion is possible: LinuxCNC itself refuses MDI while e-stopped
    r = requests.post(GW + '/mdi', json={'command': 'G0 X1'}, timeout=10)
    assert r.status_code == 409, r.text
    op('reset_safe_stop')                  # refused: the (simulated) button is still pressed
    time.sleep(3)
    assert cell()['orchestrator'] == 'SAFE_STOP'
    op('release_estop_button')
    time.sleep(2)
    op('reset_safe_stop')
    j = wait_job(jid, ('NEEDS_REAPPROVAL',), 120)
    approve(jid)
    j = wait_job(jid, ('COMPLETED', 'FAILED'), 600)
    record(j)
    assert j['status'] == 'COMPLETED', j['result']
    assert events(j, 'fault', 'safe_stop') and events(j, 'recovery', 'safe_stop_reset')


# ----------------------------------------------------------- 5 probe failure
def test_09_probe_failure_stops_machining_without_offset():
    j = run('e2e-probe-miss', {'probe_miss': True})
    assert j['status'] == 'FAILED' and j['result'] == 'PROBE_FAILED'
    assert not events(j, 'info', 'g54_from_probe')                     # no Z offset applied
    assert not any(e['data'].get('to') == 'MACHINING' for e in events(j, 'state'))
    pf = job_fault(j, 'PROBE_FAILED')[0]
    assert any('without making contact' in e for e in pf.get('errors', [])), pf
    op('clear_cell')
    wait_idle()


# -------------------------------------------------- 6 out-of-tolerance part
def test_10_invalid_measurement_never_corrects():
    j = run('e2e-meas-invalid', {'measurement_invalid': True})
    assert j['status'] == 'COMPLETED' and j['result'] == 'REJECTED_PART'
    assert not j['feedback']['correction_applied'] and not j['feedback']['part_accepted']


def test_11_out_of_tolerance_part_rejected_and_radius_corrected():
    j = run('e2e-wear', {'tool_wear_add_mm': 0.04})
    assert j['status'] == 'COMPLETED' and j['result'] == 'REJECTED_PART'
    assert not j['inspection']['passed']
    fb = j['feedback']
    assert fb['correction_applied'] and -0.031 < fb['radius_correction_mm'] < 0, fb   # bounded step 0.03
    assert events(j, 'info', 'part_transferred') and \
        any(e['data'].get('to') == 'output_reject' for e in events(j, 'info', 'part_transferred'))


def test_12_next_part_accepted_after_correction():
    j = run('e2e-after-correction')
    assert j['status'] == 'COMPLETED' and j['result'] == 'ACCEPTED', (j['result'], j['inspection'])


def test_13_large_deviation_safe_stop_without_correction():
    wait_idle()
    jid = submit('e2e-large-dev', {'measurement_bias_mm': 0.5})
    wait_job(jid, ('AWAITING_APPROVAL',), 90)
    approve(jid)
    j = wait_job(jid, ('COMPLETED', 'FAILED'), 600)
    record(j)
    assert j['result'] == 'REJECTED_PART' and j['feedback']['decision'] == 'SAFE_STOP'
    assert not j['feedback']['correction_applied']
    wait(lambda: cell()['orchestrator'] == 'SAFE_STOP', 30, 'SAFE_STOP after large deviation')
    op('reset_safe_stop')
    wait_idle()


def test_14_repeated_deviation_escalates():
    j1 = run('e2e-repeat-1', {'tool_wear_add_mm': 0.06})
    assert j1['result'] == 'REJECTED_PART' and j1['feedback']['decision'] == 'REJECT'
    j2 = run('e2e-repeat-2', {'tool_wear_add_mm': 0.06})
    assert j2['result'] == 'REJECTED_PART' and j2['feedback']['decision'] == 'SAFE_STOP'
    assert j2['feedback']['escalate'] and 'in a row' in j2['feedback']['reason']
    wait(lambda: cell()['orchestrator'] == 'SAFE_STOP', 30, 'SAFE_STOP after repeated deviations')
    op('replace_tool')                      # operator fixes the cause ...
    time.sleep(3)
    op('reset_safe_stop')                   # ... and acknowledges
    wait_idle()
