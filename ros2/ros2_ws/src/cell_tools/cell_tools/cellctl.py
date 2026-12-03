"""cellctl: command-line control of the CNC demo cell (talks to the job manager; run with ros2 run).

  ros2 run cell_tools cellctl submit [PRESET] [--approve] [--follow]   presets: see 'cellctl presets'
  ros2 run cell_tools cellctl submit --faults '{"door_jam":1}' ...     custom simulation-only faults
  ros2 run cell_tools cellctl approve|reject|cancel [JOB_ID]           default: oldest waiting job
  ros2 run cell_tools cellctl start                                    power up: reset the e-stop/safe-stop after a fresh start
  ros2 run cell_tools cellctl follow JOB_ID | show JOB_ID | list | cell | presets
  ros2 run cell_tools cellctl op clear_cell|reset_safe_stop|press_estop_button|release_estop_button|replace_tool
"""
import argparse
import json
import os
import sys
import time

from cell_tools import jm

END = ('COMPLETED', 'FAILED', 'NEEDS_REAPPROVAL', 'INVALID', 'REJECTED', 'CANCELLED')


def cell_state():
    c = jm.cell()
    return c.get('orchestrator') or 'no orchestrator', c


def explain_blocked(c):
    st = c.get('orchestrator') or 'no orchestrator'
    if st == 'SAFE_STOP':
        return (f"cell is in SAFE_STOP ({c.get('safe_stop')}): it will not start jobs. "
                "After a fresh LinuxCNC start this is normal -> run: ros2 run cell_tools cellctl start")
    if st == 'no orchestrator':
        return 'orchestrator is not running (is cell.launch.py up?)'
    if st != 'IDLE':
        return f'cell is busy ({st}); the job waits in the queue'
    return None


def start(timeout=45):
    st, c = cell_state()
    if st == 'SAFE_STOP':
        print(f"cell in SAFE_STOP ({c.get('safe_stop')}): releasing e-stop and resetting ...")
        print(jm.operator('release_estop_button', who='cli'))   # harmless if the button is not pressed
        time.sleep(4)
        print(jm.operator('reset_safe_stop', who='cli'))
        for _ in range(timeout):
            st, c = cell_state()
            if st != 'SAFE_STOP':
                break
            time.sleep(1)
        else:
            sys.exit(f"still in SAFE_STOP: {c.get('needs_operator') or c.get('safe_stop')}")
    print(f'cell ready: {st}')


def show(jid):
    j = jm.job(jid)
    print(f"{j['id']} {j['name']}: {j['status']}  result={j['result']}  step={j['step']}  part={j['part_id']}")
    print(f"  sim_faults={j['sim_faults']}  metrics={j['metrics']}")
    if j['validation']:
        print(f"  validation (LinuxCNC rs274): valid={j['validation']['valid']} problems={j['validation']['problems']}")
    for f in (j['inspection'] or {}).get('features', []):
        print(f"  {f['feature']:<20} nominal {f['nominal']:7.3f}  measured {f['measured']}  dev {f['deviation']}  "
              f"tol ±{f['tolerance']}  {'ok' if f['pass'] else 'OUT'}")
    if j['feedback']:
        print(f"  feedback: {j['feedback']}")
    for e in j['events']:
        if e['kind'] in ('fault', 'recovery', 'human'):
            print(f"  {time.strftime('%H:%M:%S', time.localtime(e['ts']))} {e['kind']:<8} {e['event']:<24} "
                  f"{json.dumps(e['data'])[:140]}")
    return j


def follow(jid, timeout=1800):
    last, t0 = None, time.time()
    while time.time() - t0 < timeout:
        j = jm.job(jid)
        cur = (j['status'], j['step'])
        if cur != last:
            print(f'{time.time() - t0:6.0f}s  {j["status"]:<18} {j["step"]}', flush=True)
            last = cur
        if j['status'] in END:
            break
        time.sleep(1)
    show(jid)


def main(argv=None):
    # 'cellctl list | head': the reader may close the pipe early. Exit quietly with status 0 (not by SIGPIPE:
    # 'ros2 run' then prints its own BrokenPipe traceback while reporting the signal).
    try:
        _main(argv)
        sys.stdout.flush()
    except BrokenPipeError:
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        sys.exit(0)


def _main(argv=None):
    sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser(prog='cellctl', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd')
    ap.add_argument('arg', nargs='?')
    ap.add_argument('--faults', help='JSON sim_faults (overrides the preset)')
    ap.add_argument('--name')
    ap.add_argument('--template', default='rect_boss_40x30')
    ap.add_argument('--approve', action='store_true', help='approve as soon as LinuxCNC validation passed')
    ap.add_argument('--follow', action='store_true')
    a = ap.parse_args(argv)
    try:
        if a.cmd == 'presets':
            for k, v in jm.PRESETS.items():
                print(f'  {k:<22} {json.dumps(v)}')
        elif a.cmd == 'submit':
            preset = a.arg or 'nominal'
            if preset not in jm.PRESETS:
                sys.exit(f'unknown preset {preset!r}; see: cellctl presets')
            faults = json.loads(a.faults) if a.faults else jm.PRESETS[preset]
            j = jm.submit(a.name or f'cli-{preset}', faults, template=a.template)
            print('submitted', j['id'], 'faults', json.dumps(faults))
            why = explain_blocked(cell_state()[1])
            if why:
                print('NOTE:', why)
            if a.approve:
                s = None
                for n in range(180):
                    s = jm.job(j['id'])['status']
                    if s in ('AWAITING_APPROVAL', 'INVALID'):
                        break
                    if n and n % 10 == 0:
                        print(f"  waiting for validation ... job {s}; {explain_blocked(cell_state()[1]) or 'cell ' + cell_state()[0]}",
                              flush=True)
                    time.sleep(1)
                if s != 'AWAITING_APPROVAL':
                    show(j['id'])
                    return
                jm.act(j['id'], 'approve', operator='cli')
                print('approved (LinuxCNC validation passed)')
            if a.follow:
                follow(j['id'])
        elif a.cmd in ('approve', 'reject', 'cancel'):
            jid = a.arg
            if jid is None:
                w = jm.oldest(('AWAITING_APPROVAL', 'NEEDS_REAPPROVAL'))
                if w is None:
                    sys.exit('no job awaiting (re)approval')
                jid = w['id']
            print(jid, '->', jm.act(jid, a.cmd, operator='cli')['status'])
        elif a.cmd == 'start':
            start()
        elif a.cmd == 'follow':
            follow(a.arg)
        elif a.cmd == 'show':
            show(a.arg)
        elif a.cmd == 'list':
            for j in jm.jobs():
                print(f"{j['id']} {j['status']:<18} {str(j['result']):<18} {j['name']:<26} faults={len(j['faults'])}")
        elif a.cmd == 'cell':
            print(json.dumps(jm.cell(), indent=1))
        elif a.cmd == 'op':
            if a.arg not in jm.OPERATOR:
                sys.exit(f'operator command must be one of {jm.OPERATOR}')
            print(jm.operator(a.arg, who='cli'))
        else:
            ap.print_help()
    except jm.JobManagerError as e:
        sys.exit(str(e))


if __name__ == '__main__':
    main()
