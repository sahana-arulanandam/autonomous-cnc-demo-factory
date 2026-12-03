"""Small job-manager HTTP client shared by cellctl, the RViz commander and the batch runner (no ROS)."""
import requests

JM = 'http://127.0.0.1:8000'

# Named job presets (sim_faults are SIMULATION-ONLY fault injection; detection/recovery is the cell's own)
PRESETS = {
    'nominal': {},
    'door_jam_1': {'door_jam': 1},
    'door_jam_3': {'door_jam': 3},
    'nav_block_1': {'nav_block': {'station': 'cnc', 'count': 1}},
    'nav_block_persistent': {'nav_block': {'station': 'cnc', 'count': 9}},
    'program_abort': {'program_abort_at_s': 3.0},
    'estop': {'estop_at_s': 3.0},
    'probe_miss': {'probe_miss': True},
    'tool_wear': {'tool_wear_add_mm': 0.04},
    'measurement_bias': {'measurement_bias_mm': 0.5},
    'measurement_invalid': {'measurement_invalid': True},
    'camera_invalid': {'camera_invalid': True},
}
OPERATOR = ('clear_cell', 'reset_safe_stop', 'press_estop_button', 'release_estop_button', 'replace_tool')


class JobManagerError(RuntimeError):
    pass


def api(method, path, body=None, base=JM, timeout=10):
    try:
        r = requests.request(method, base + path, json=body, timeout=timeout)
    except requests.RequestException as e:
        raise JobManagerError(f'job manager unreachable at {base}: {e}')
    if r.status_code >= 400:
        try:
            detail = r.json().get('detail')
        except ValueError:
            detail = r.text
        raise JobManagerError(f'{method} {path}: HTTP {r.status_code}: {detail}')
    return r.json()


def submit(name, faults=None, template='rect_boss_40x30', **kw):
    return api('POST', '/api/jobs', {'name': name, 'template': template, 'sim_faults': faults or {}}, **kw)


def job(jid, **kw):
    return api('GET', f'/api/jobs/{jid}', **kw)


def jobs(**kw):
    return api('GET', '/api/jobs', **kw)


def act(jid, action, operator='operator', **kw):
    return api('POST', f'/api/jobs/{jid}/do/{action}', {'operator': operator}, **kw)


def operator(cmd, who='operator', **kw):
    return api('POST', f'/api/operator/{cmd}', {'operator': who}, **kw)


def cell(**kw):
    return api('GET', '/api/cell', **kw)


def oldest(statuses, **kw):
    for j in jobs(**kw):
        if j['status'] in statuses:
            return j
    return None
