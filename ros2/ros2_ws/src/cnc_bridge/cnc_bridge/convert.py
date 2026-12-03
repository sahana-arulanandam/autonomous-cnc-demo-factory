"""Gateway JSON (mm) -> ROS messages (SI). The ONLY place where mm <-> m conversion happens."""
from cnc_interfaces.msg import ControllerStatus, IoState, ProgramState

MM_TO_M = 1e-3
M_TO_MM = 1e3


def mm3_to_m(v):
    if v is None:
        return [0.0, 0.0, 0.0]
    return [float(x) * MM_TO_M for x in v[:3]]


def m_from_mm(x):
    return 0.0 if x is None else float(x) * MM_TO_M


def m_to_mm(x):
    return float(x) * M_TO_MM


def status_msg(snap, stamp, latency_s):
    """Build ControllerStatus from a /status result. snap may be a disconnected stub."""
    m = ControllerStatus()
    m.header.stamp = stamp
    m.gateway_reachable = True
    m.gateway_latency_s = float(latency_s)
    m.connected = bool(snap.get('connected'))
    if not m.connected:
        m.reason = str(snap.get('reason') or 'controller not connected')
        return m
    mach = snap['machine']
    m.task_state = mach['task_state']
    m.estop = bool(mach['estop'])
    m.ext_estop_pressed = bool(mach.get('ext_estop_pressed', False))
    m.all_homed = bool(mach['all_homed'])
    m.task_mode = mach['task_mode']
    m.interp_state = mach['interp_state']
    m.exec_state = mach['exec_state']
    m.paused = bool(mach['paused'])
    pos = snap['position']
    m.position_machine_m = mm3_to_m(pos['machine_mm'])
    m.position_work_valid = pos.get('work_mm') is not None
    m.position_work_m = mm3_to_m(pos.get('work_mm'))
    m.velocity_m_s = float(pos.get('current_velocity_mm_s', 0.0)) * MM_TO_M
    off = snap['offsets']
    m.work_offset_name = off.get('g5x_name', '')
    m.work_offset_m = mm3_to_m(off['g5x_mm'])
    m.g92_offset_m = mm3_to_m(off['g92_mm'])
    m.tool_length_offset_m = mm3_to_m(off['tool_length_offset_mm'])
    m.tool_in_spindle = int(snap['tool']['in_spindle'])
    table = snap['tool'].get('table') or []
    m.tool_ids = [int(t['tool']) for t in table]
    m.tool_radius_m = [float(t['diameter_mm']) / 2.0 * MM_TO_M for t in table]
    m.tool_length_m = [float(t['length_mm']) * MM_TO_M for t in table]
    m.probe_tripped = bool(snap['probe']['tripped'])
    m.probed_position_machine_m = mm3_to_m(snap['probe']['probed_position_mm'])
    return m


def unreachable_status_msg(stamp, reason):
    m = ControllerStatus()
    m.header.stamp = stamp
    m.gateway_reachable = False
    m.connected = False
    m.reason = reason
    return m


def joint_positions_m(snap):
    """Controller joint feedback (stat.joint_actual_position) in metres."""
    return mm3_to_m(snap['position']['joints_mm'])


def io_msg(snap, stamp):
    m = IoState()
    m.header.stamp = stamp
    io = snap['io']
    m.output_names = list(io['outputs'].keys())
    m.output_values = [bool(v) for v in io['outputs'].values()]
    m.input_names = list(io['inputs'].keys())
    m.input_values = [bool(v) for v in io['inputs'].values()]
    return m


def program_msg(rec, stamp, current_line=0):
    m = ProgramState()
    m.header.stamp = stamp
    if not rec:
        m.state = 'NONE'
        return m
    m.run_id = rec.get('run_id') or ''
    m.program = rec.get('program') or ''
    m.state = rec.get('state') or 'NONE'
    m.fault_code = rec.get('fault_code') or ''
    m.reason = rec.get('reason') or ''
    m.current_line = int(current_line or rec.get('final_line') or 0)
    m.duration_s = float(rec.get('duration_s') or 0.0)
    m.end_marker_seen = bool(rec.get('end_marker_seen'))
    m.errors = [str(e) for e in (rec.get('errors') or [])]
    return m
