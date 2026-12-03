"""CNC demo job manager (FastAPI, no ROS). Jobs are JSON files; no database.

Humans: create jobs, approve / reject / re-approve, operator commands, watch the cell.
Orchestrator: polls /api/orchestrator/next, posts job updates, events and cell status.
Simulation-only fault injection is part of the job spec (sim_faults) and labelled as such.
"""
import json
import os
import re
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field

ROOT = Path(__file__).resolve().parent
DATA = Path(os.environ.get('JOB_DATA_DIR', ROOT / 'data'))
JOBS = DATA / 'jobs'
JOBS.mkdir(parents=True, exist_ok=True)
TEMPLATES = ROOT / 'templates'
LOCK = threading.RLock()
MAX_PROGRAM = 256 * 1024
NAME_RE = re.compile(r'^[A-Za-z0-9 _.-]{1,64}$')

# simulation-only fault keys accepted in a job spec, with their types (spec section 6 + extras)
SIM_FAULTS = {
    'door_jam': int, 'nav_block': dict, 'program_abort_at_s': float, 'estop_at_s': float,
    'probe_miss': bool, 'placement_mm': list, 'tool_wear_add_mm': float, 'measurement_bias_mm': float,
    'measurement_invalid': bool, 'camera_invalid': bool,
}
# who may move a job between which statuses
HUMAN = {'approve': ({'AWAITING_APPROVAL', 'NEEDS_REAPPROVAL'}, 'APPROVED'),
         'reject': ({'AWAITING_APPROVAL', 'NEEDS_REAPPROVAL', 'INVALID'}, 'REJECTED'),
         'cancel': ({'SUBMITTED', 'AWAITING_APPROVAL', 'INVALID', 'NEEDS_REAPPROVAL'}, 'CANCELLED')}
OPERATOR_COMMANDS = {'clear_cell', 'reset_safe_stop', 'release_estop_button', 'press_estop_button', 'replace_tool'}

app = FastAPI(title='CNC demo job manager', version='1.0')
CELL: dict[str, Any] = {'updated': None, 'orchestrator': 'unknown'}
COMMANDS: list[dict] = []


def _path(job_id):
    if not re.fullmatch(r'J[0-9a-f]{8}', job_id):
        raise HTTPException(404, 'no such job')
    return JOBS / f'{job_id}.json'


def load(job_id):
    p = _path(job_id)
    if not p.exists():
        raise HTTPException(404, 'no such job')
    return json.loads(p.read_text())


def save(job):
    job['updated'] = time.time()
    tmp = _path(job['id']).with_suffix('.tmp')
    tmp.write_text(json.dumps(job, indent=1))
    tmp.replace(_path(job['id']))


def all_jobs():
    return sorted((json.loads(p.read_text()) for p in JOBS.glob('J*.json')), key=lambda j: j['created'])


def event(job, kind, name, data=None, source='job_manager'):
    job.setdefault('events', []).append({'ts': time.time(), 'kind': kind, 'event': name, 'source': source,
                                         'data': data or {}})


class JobIn(BaseModel):
    name: str = Field(..., description='human-readable job name')
    template: Optional[str] = Field(None, description='program template name (see /api/templates)')
    program: Optional[str] = Field(None, description='G-code text (instead of a template)')
    sim_faults: dict = Field(default_factory=dict, description='SIMULATION-ONLY fault injection')


def validate_spec(j: JobIn):
    """Job-specification checks. G-code itself is validated later by LinuxCNC's interpreter."""
    problems = []
    if not NAME_RE.match(j.name):
        problems.append('name must be 1-64 chars [A-Za-z0-9 _.-]')
    if bool(j.template) == bool(j.program):
        problems.append('give exactly one of template / program')
    text = j.program
    if j.template:
        f = TEMPLATES / f'{j.template}.ngc'
        if not re.fullmatch(r'[A-Za-z0-9_-]+', j.template) or not f.exists():
            problems.append(f'unknown template {j.template!r}')
        else:
            text = f.read_text()
    if text is not None:
        if not text.strip():
            problems.append('program is empty')
        if len(text.encode()) > MAX_PROGRAM:
            problems.append('program larger than 256 KiB')
    for k, v in j.sim_faults.items():
        if k not in SIM_FAULTS:
            problems.append(f'unknown sim fault {k!r}')
        elif not isinstance(v, SIM_FAULTS[k]) and not (SIM_FAULTS[k] is float and isinstance(v, int)):
            problems.append(f'sim fault {k} must be {SIM_FAULTS[k].__name__}')
    return problems, text


@app.get('/api/templates')
def templates():
    return sorted(p.stem for p in TEMPLATES.glob('*.ngc'))


@app.post('/api/jobs', status_code=201)
def create_job(j: JobIn):
    problems, text = validate_spec(j)
    if problems:
        raise HTTPException(422, {'problems': problems})
    job_id = 'J' + uuid.uuid4().hex[:8]
    job = {'id': job_id, 'name': j.name, 'created': time.time(), 'template': j.template, 'program_text': text,
           'sim_faults': j.sim_faults, 'status': 'SUBMITTED', 'step': None, 'validation': None,
           'approval': None, 'part_id': None, 'inspection': None, 'feedback': None, 'metrics': {},
           'faults': [], 'recoveries': [], 'result': None, 'events': []}
    event(job, 'info', 'job_submitted', {'sim_faults': j.sim_faults})
    with LOCK:
        save(job)
    return job


@app.get('/api/jobs')
def list_jobs():
    with LOCK:
        return [{k: v for k, v in j.items() if k not in ('program_text', 'events')} for j in all_jobs()]


@app.get('/api/jobs/{job_id}')
def get_job(job_id: str):
    with LOCK:
        return load(job_id)


class HumanAction(BaseModel):
    operator: str = 'operator'
    note: str = ''


@app.post('/api/jobs/{job_id}/do/{action}')
def human_action(job_id: str, action: str, body: HumanAction):
    if action not in HUMAN:
        raise HTTPException(404, f'unknown action {action}')
    allowed, new = HUMAN[action]
    with LOCK:
        job = load(job_id)
        if job['status'] not in allowed:
            raise HTTPException(409, f"cannot {action} a job in status {job['status']}")
        if action == 'approve':
            if job['status'] == 'AWAITING_APPROVAL' and not (job.get('validation') or {}).get('valid'):
                raise HTTPException(409, 'program was not validated by LinuxCNC')
            job['approval'] = {'by': body.operator, 'at': time.time(), 'note': body.note,
                               'reapproval': job['status'] == 'NEEDS_REAPPROVAL'}
        job['status'] = new
        event(job, 'human', f'job_{action}', {'operator': body.operator, 'note': body.note})
        save(job)
        return job


# ------------------------------------------------------------ orchestrator API
@app.get('/api/orchestrator/next')
def next_job():
    """Oldest job the orchestrator should act on: validation first, then approved work."""
    with LOCK:
        jobs = all_jobs()
        for status in ('SUBMITTED', 'APPROVED'):
            for j in jobs:
                if j['status'] == status:
                    return j
    return None


class JobUpdate(BaseModel):
    status: Optional[str] = None
    step: Optional[str] = None
    validation: Optional[dict] = None
    part_id: Optional[str] = None
    inspection: Optional[dict] = None
    feedback: Optional[dict] = None
    metrics: Optional[dict] = None
    result: Optional[str] = None
    program_path: Optional[str] = None


@app.post('/api/jobs/{job_id}/update')
def update_job(job_id: str, u: JobUpdate):
    with LOCK:
        job = load(job_id)
        for k, v in u.model_dump(exclude_none=True).items():
            if k == 'metrics':
                job['metrics'].update(v)
            else:
                job[k] = v
        save(job)
        return {'ok': True}


class EventIn(BaseModel):
    kind: str          # info | fault | recovery | state | human
    event: str
    data: dict = Field(default_factory=dict)
    source: str = 'orchestrator'


@app.post('/api/jobs/{job_id}/event')
def post_event(job_id: str, e: EventIn):
    with LOCK:
        job = load(job_id)
        event(job, e.kind, e.event, e.data, e.source)
        if e.kind == 'fault':
            job['faults'].append({'ts': time.time(), 'event': e.event, **e.data})
        if e.kind == 'recovery':
            job['recoveries'].append({'ts': time.time(), 'event': e.event, **e.data})
        save(job)
        return {'ok': True}


@app.post('/api/cell')
def post_cell(c: dict):
    CELL.update(c)
    CELL['updated'] = time.time()
    return {'ok': True}


@app.get('/api/cell')
def get_cell():
    return {**CELL, 'pending_commands': [c['command'] for c in COMMANDS]}


@app.post('/api/operator/{command}')
def operator_command(command: str, body: HumanAction):
    if command not in OPERATOR_COMMANDS:
        raise HTTPException(404, f'unknown command; one of {sorted(OPERATOR_COMMANDS)}')
    with LOCK:
        COMMANDS.append({'command': command, 'operator': body.operator, 'ts': time.time()})
    return {'queued': command}


@app.get('/api/operator/commands')
def take_commands():
    """Orchestrator consumes pending operator commands (FIFO)."""
    with LOCK:
        out = list(COMMANDS)
        COMMANDS.clear()
    return out
