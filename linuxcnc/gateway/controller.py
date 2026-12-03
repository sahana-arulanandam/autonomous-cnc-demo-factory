"""LinuxCNC controller wrapper. The ONLY module in the project that imports `linuxcnc`.

Threads:
  * monitor thread  - polls linuxcnc.stat at monitor_hz, drains the error channel,
                      tracks the active program run, detects disconnect/reconnect.
  * request threads - issue commands, serialised by one command lock. Every command
                      is confirmed by reading controller state back; nothing is
                      reported as successful just because it was sent.
"""
import itertools
import math
import os
import re
import subprocess
import threading
import time
import uuid
from collections import OrderedDict, deque

import linuxcnc

import validate as validate_mod
from iomap import IoMapError

LOCKFILE = "/tmp/linuxcnc.lock"

TASK_STATE = {linuxcnc.STATE_ESTOP: "ESTOP", linuxcnc.STATE_ESTOP_RESET: "ESTOP_RESET",
              linuxcnc.STATE_OFF: "OFF", linuxcnc.STATE_ON: "ON"}
TASK_MODE = {linuxcnc.MODE_MANUAL: "MANUAL", linuxcnc.MODE_AUTO: "AUTO", linuxcnc.MODE_MDI: "MDI"}
INTERP = {linuxcnc.INTERP_IDLE: "IDLE", linuxcnc.INTERP_READING: "READING",
          linuxcnc.INTERP_PAUSED: "PAUSED", linuxcnc.INTERP_WAITING: "WAITING"}
EXEC = {linuxcnc.EXEC_ERROR: "ERROR", linuxcnc.EXEC_DONE: "DONE",
        linuxcnc.EXEC_WAITING_FOR_MOTION: "WAITING_FOR_MOTION",
        linuxcnc.EXEC_WAITING_FOR_MOTION_QUEUE: "WAITING_FOR_MOTION_QUEUE",
        linuxcnc.EXEC_WAITING_FOR_IO: "WAITING_FOR_IO",
        linuxcnc.EXEC_WAITING_FOR_MOTION_AND_IO: "WAITING_FOR_MOTION_AND_IO",
        linuxcnc.EXEC_WAITING_FOR_DELAY: "WAITING_FOR_DELAY",
        linuxcnc.EXEC_WAITING_FOR_SYSTEM_CMD: "WAITING_FOR_SYSTEM_CMD",
        linuxcnc.EXEC_WAITING_FOR_SPINDLE_ORIENTED: "WAITING_FOR_SPINDLE_ORIENTED"}
MSG_KIND = {linuxcnc.NML_ERROR: "nml_error", linuxcnc.OPERATOR_ERROR: "operator_error",
            linuxcnc.NML_TEXT: "nml_text", linuxcnc.OPERATOR_TEXT: "operator_text",
            linuxcnc.NML_DISPLAY: "nml_display", linuxcnc.OPERATOR_DISPLAY: "operator_display"}
ERROR_KINDS = {linuxcnc.NML_ERROR, linuxcnc.OPERATOR_ERROR}

RUN_ACTIVE = "RUNNING"
# LinuxCNC processes that must be alive. NML shared memory outlives them, so stat.poll()
# keeps returning frozen data after a crash - liveness is checked per process (J-013).
CRITICAL_PROCS = ("milltask", "io", "linuxcncsvr")
_MDI_FORBIDDEN = re.compile(r"[\r\n\x00]")


class GatewayError(Exception):
    """Error with a stable machine-readable code, an HTTP status and details."""

    def __init__(self, code, message, http_status=409, details=None):
        super().__init__(message)
        self.code = code
        self.message = message
        self.http_status = http_status
        self.details = details or {}


def _r(v, n=4):
    return [round(x, n) for x in v]


class Controller:
    def __init__(self, cfg, iomap, log, on_session_lost=None):
        self.cfg = cfg
        # Called when a connected LinuxCNC session ends. libtooldata maps ~/.tool.mmap once
        # per process, so an in-process reconnect would serve a STALE tool table after a
        # LinuxCNC restart (DEV_JOURNAL J-011). The server re-executes itself instead.
        self._on_session_lost = on_session_lost
        self.iomap = iomap
        self.log = log
        self.t = cfg["timeouts_s"]
        self.end_marker = cfg["end_marker"]
        self.fault_prefix = cfg["fault_prefix"]
        self.programs_dir = os.path.realpath(cfg["programs_dir"])
        self.ini = linuxcnc.ini(cfg["ini_file"])
        self.limits = {ax: (float(self.ini.find(f"AXIS_{ax}", "MIN_LIMIT")),
                            float(self.ini.find(f"AXIS_{ax}", "MAX_LIMIT"))) for ax in "XYZ"}
        self.tool_table_file = self.ini.find("EMCIO", "TOOL_TABLE")

        self._cmd_lock = threading.RLock()      # serialises all commands
        self._state_lock = threading.Lock()     # snapshot / run records
        self._err_lock = threading.Lock()       # error channel + buffer
        self._stop = threading.Event()

        self._io_lock = threading.Lock()        # world-side (sim) I/O path, independent of _cmd_lock
        self._iostat = None     # stat used by the world-side path
        self._stat = None       # monitor-thread stat
        self._cstat = None      # command-thread stat
        self._cmd = None        # command channel for requests
        self._mon_cmd = None    # command channel for monitor-initiated aborts (timeouts)
        self._errch = None
        self._connected = False
        self._connect_error = "not connected yet"
        self._query_lock = threading.Lock()     # on-demand status snapshots
        self._qstat = None

        self._procs = {}
        self._err_seq = itertools.count(1)
        self._last_seq = 0
        self._errors = deque(maxlen=300)
        self._run = None
        self._runs = OrderedDict()              # run_id -> record (last 50)
        self._sim = {"ext_estop_pressed": False, "probe_surface_z_machine_mm": None}

        self._monitor = threading.Thread(target=self._monitor_loop, name="monitor", daemon=True)
        # The message channel is single-consumer; a GUI (AXIS) competes for it (J-027). Drain it fast so
        # we usually get the text - but outcomes never depend on it (status outputs decide).
        self._drainer = threading.Thread(target=self._drain_loop, name="message_drain", daemon=True)
        so, sa = iomap.status_outputs, iomap.status_analog
        self._end_pin = so["program_end"]["pin"] if "program_end" in so else None
        self._fault_ao = sa["fault_code"]["pin"] if "fault_code" in sa else None
        self._probe_ao = sa["probe_z"]["pin"] if "probe_z" in sa else None

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._monitor.start()
        self._drainer.start()

    def _drain_loop(self):
        while not self._stop.is_set():
            try:
                if self._connected:
                    self.drain_errors()
            except Exception as e:  # noqa: BLE001 - the monitor handles reconnection
                self.log("drain_exception", error=repr(e))
            self._stop.wait(0.01)

    def stop(self):
        self._stop.set()
        self._monitor.join(timeout=3)

    def _find_procs(self):
        """PIDs of our LinuxCNC processes, matched by name AND our INI path (host PID namespace
        is shared with other containers, so name alone is not enough)."""
        ini = self.cfg["ini_file"].encode()
        found = {}
        for d in os.listdir("/proc"):
            if not d.isdigit():
                continue
            try:
                with open(f"/proc/{d}/comm") as f:
                    comm = f.read().strip()
                if comm in CRITICAL_PROCS and comm not in found:
                    with open(f"/proc/{d}/cmdline", "rb") as f:
                        if ini in f.read().split(b"\0"):
                            found[comm] = int(d)
            except OSError:
                continue
        return found

    def _procs_alive(self):
        for name, pid in self._procs.items():
            try:
                with open(f"/proc/{pid}/comm") as f:
                    if f.read().strip() != name:
                        return name
            except OSError:
                return name
        return None

    def _connect(self):
        if not os.path.exists(LOCKFILE):
            raise linuxcnc.error("LinuxCNC not running (no lock file)")
        procs = self._find_procs()
        missing = [p for p in CRITICAL_PROCS if p not in procs]
        if missing:
            raise linuxcnc.error(f"LinuxCNC incomplete: {', '.join(missing)} not running "
                                 "(restart with scripts/stop_linuxcnc.sh && scripts/start_linuxcnc.sh)")
        self._procs = procs
        stat, cstat, iostat, qstat = linuxcnc.stat(), linuxcnc.stat(), linuxcnc.stat(), linuxcnc.stat()
        stat.poll()
        cstat.poll()
        if not stat.ini_filename:
            raise linuxcnc.error("LinuxCNC starting (task has not published status yet)")
        if os.path.realpath(stat.ini_filename) != os.path.realpath(self.cfg["ini_file"]):
            raise linuxcnc.error(f"running LinuxCNC uses {stat.ini_filename}, not our config")
        self._stat, self._cstat, self._iostat = stat, cstat, iostat
        with self._query_lock:
            self._qstat = qstat
        self._cmd, self._mon_cmd = linuxcnc.command(), linuxcnc.command()
        with self._err_lock:
            self._errch = linuxcnc.error_channel()
        # fresh HAL after a (re)start: world-side state is as base.hal/io.hal set it
        self._sim = {"ext_estop_pressed": False, "probe_surface_z_machine_mm": None}
        self._connected = True
        self.log("controller_connected", ini=stat.ini_filename, processes=procs)

    def _disconnect(self, reason):
        was_connected = self._connected
        if was_connected:
            self.log("controller_disconnected", reason=reason)
        self._connected = False
        self._connect_error = reason
        self._stat = self._cstat = self._iostat = self._cmd = self._mon_cmd = None
        with self._err_lock:
            self._errch = None
        with self._query_lock:
            self._qstat = None
        with self._state_lock:
            if self._run and self._run["state"] == RUN_ACTIVE:
                self._finish_run(self._run, "DISCONNECTED", "controller connection lost during run")
        if was_connected and self._on_session_lost:
            self._on_session_lost(reason)

    # ------------------------------------------------------------------ monitor
    def _monitor_loop(self):
        period = 1.0 / float(self.cfg["monitor_hz"])
        while not self._stop.is_set():
            try:
                if not self._connected:
                    self._connect()
                if not os.path.exists(LOCKFILE):
                    raise linuxcnc.error("LinuxCNC stopped (lock file removed)")
                dead = self._procs_alive()
                if dead:
                    raise linuxcnc.error(f"LinuxCNC process '{dead}' (pid {self._procs[dead]}) exited")
                self._stat.poll()
                self.drain_errors()
                with self._state_lock:
                    if self._run and self._run["state"] == RUN_ACTIVE:
                        self._update_run(self._run, self._stat)
                time.sleep(period)
            except linuxcnc.error as e:
                self._disconnect(str(e))
                self._stop.wait(float(self.cfg["reconnect_period_s"]))
            except Exception as e:  # never let the monitor die silently
                self.log("monitor_exception", error=repr(e))
                self._disconnect(f"monitor exception: {e!r}")
                self._stop.wait(float(self.cfg["reconnect_period_s"]))

    def drain_errors(self):
        """Read all pending messages from the LinuxCNC error channel into the buffer."""
        with self._err_lock:
            if self._errch is None:
                return
            while True:
                m = self._errch.poll()
                if not m:
                    break
                kind, text = m
                text = text.strip()
                rec = {"seq": next(self._err_seq), "ts": time.time(),
                       "kind": MSG_KIND.get(kind, str(kind)), "is_error": kind in ERROR_KINDS,
                       "text": text}
                self._last_seq = rec["seq"]
                self._errors.append(rec)
                self.log("controller_message", **rec)
                with self._state_lock:
                    run = self._run
                    if run and run["state"] == RUN_ACTIVE:
                        run["messages"].append(rec)
                        if rec["is_error"]:
                            run["errors"].append(rec["text"])
                            if self.fault_prefix in text and run["fault_code"] is None:
                                run["fault_code"] = text.split(self.fault_prefix, 1)[1].strip().split()[0]
                        elif self.end_marker in text:
                            run["end_marker_seen"] = True

    def messages_since(self, seq):
        with self._err_lock:
            return [m for m in self._errors if m["seq"] > seq]

    def _current_seq(self):
        self.drain_errors()
        return self._last_seq

    # ------------------------------------------------------------------ snapshot
    def _tool_table(self, s):
        seen, out = set(), []
        for t in s.tool_table:
            if t.id > 0 and t.id not in seen:
                seen.add(t.id)
                out.append({"tool": t.id, "diameter_mm": round(t.diameter, 6),
                            "length_mm": round(t.zoffset, 6)})
        return out

    def _build_snapshot(self, s):
        g5x, g92, tlo = list(s.g5x_offset[:3]), list(s.g92_offset[:3]), list(s.tool_offset[:3])
        mach = list(s.actual_position[:3])
        work = None
        if abs(s.rotation_xy) < 1e-9:
            # LinuxCNC DRO convention: work = machine - G5x - G92 - tool length offset
            work = _r([mach[i] - g5x[i] - g92[i] - tlo[i] for i in range(3)])
        dout, din = s.dout, s.din
        run = self._run
        return {
            "connected": True,
            "ts": time.time(),
            "processes": dict(self._procs),
            "machine": {
                "task_state": TASK_STATE.get(s.task_state, str(s.task_state)),
                "estop": bool(s.estop),
                "enabled": bool(s.enabled),
                "homed": [bool(h) for h in s.homed[:3]],
                "all_homed": all(s.homed[:3]),
                "task_mode": TASK_MODE.get(s.task_mode, str(s.task_mode)),
                "interp_state": INTERP.get(s.interp_state, str(s.interp_state)),
                "exec_state": EXEC.get(s.exec_state, str(s.exec_state)),
                "paused": bool(s.paused),
                "ext_estop_pressed": self._sim["ext_estop_pressed"],
            },
            "program": {
                "file": s.file,
                "current_line": s.current_line,
                "motion_line": s.motion_line,
                "run_id": run["run_id"] if run else None,
                "run_state": run["state"] if run else None,
            },
            "position": {
                "machine_mm": _r(mach),
                "joints_mm": _r(s.joint_actual_position[:3]),
                "work_mm": work,
                "current_velocity_mm_s": round(s.current_vel, 4),
                "units": "mm",
            },
            "offsets": {
                "g5x_index": s.g5x_index,
                "g5x_name": f"G5{3 + s.g5x_index}" if 1 <= s.g5x_index <= 6 else str(s.g5x_index),
                "g5x_mm": _r(g5x),
                "g92_mm": _r(g92),
                "rotation_xy_deg": s.rotation_xy,
                "tool_length_offset_mm": _r(tlo),
            },
            "tool": {"in_spindle": s.tool_in_spindle, "table": self._tool_table(s)},
            "io": {
                "outputs": {n: int(dout[o["pin"]]) for n, o in self.iomap.outputs.items()},
                "inputs": {n: int(din[i["pin"]]) for n, i in self.iomap.inputs.items()},
            },
            "probe": {
                "tripped": bool(s.probe_tripped),
                "probing": bool(s.probing),
                "input": int(s.probe_val),
                "probed_position_mm": _r(s.probed_position[:3]),
                "sim_surface_z_machine_mm": self._sim["probe_surface_z_machine_mm"],
            },
        }

    def snapshot(self):
        """Fresh controller snapshot (own stat poll; never a cached copy, so a client that
        just got a confirmed write never reads pre-write state - DEV_JOURNAL J-010)."""
        with self._query_lock:
            if not self._connected or self._qstat is None:
                return {"connected": False, "reason": self._connect_error}
            try:
                self._qstat.poll()
            except linuxcnc.error as e:
                return {"connected": False, "reason": f"stat poll failed: {e}"}
            return self._build_snapshot(self._qstat)

    # ------------------------------------------------------------------ helpers
    def _require_connected(self):
        if not self._connected or self._cmd is None:
            raise GatewayError("controller_unavailable",
                               f"LinuxCNC not connected: {self._connect_error}", 503)

    def _poll(self, st=None):
        st = st or self._cstat
        if st is None:
            raise GatewayError("controller_unavailable", "LinuxCNC not connected", 503)
        try:
            st.poll()
        except linuxcnc.error as e:
            raise GatewayError("controller_unavailable", f"stat poll failed: {e}", 503)
        return st

    def _wait(self, pred, timeout, what, st=None):
        end = time.monotonic() + timeout
        while True:
            s = self._poll(st)
            if pred(s):
                return s
            if time.monotonic() >= end:
                raise GatewayError("timeout", f"timed out after {timeout:.1f}s waiting for {what}",
                                   504, {"waiting_for": what, "timeout_s": timeout})
            time.sleep(0.02)

    def _ack(self, what, timeout=None):
        r = self._cmd.wait_complete(timeout or self.t["command_ack"])
        if r == -1:
            raise GatewayError("timeout", f"LinuxCNC did not acknowledge {what}", 504)
        if r == linuxcnc.RCS_ERROR:
            errs = [m["text"] for m in self.messages_since(0)[-3:] if m["is_error"]]
            raise GatewayError("command_rejected", f"LinuxCNC rejected {what}", 409, {"recent_errors": errs})
        return r

    def _run_active(self):
        with self._state_lock:
            return self._run is not None and self._run["state"] == RUN_ACTIVE

    def _require_ready(self, allow_run=False):
        self._require_connected()
        s = self._poll()
        if s.task_state == linuxcnc.STATE_ESTOP or s.estop:
            raise GatewayError("estop_active", "machine is in E-stop; reset required", 409)
        if s.task_state != linuxcnc.STATE_ON:
            raise GatewayError("machine_off", "machine is not ON; call /machine/enable", 409)
        if not all(s.homed[:3]):
            raise GatewayError("not_homed", "machine is not homed; call /machine/enable", 409)
        if not allow_run and (self._run_active() or s.interp_state != linuxcnc.INTERP_IDLE):
            raise GatewayError("busy", "a program or MDI command is running", 409)
        return s

    MODE_ATTEMPTS = 4

    def _set_mode(self, mode):
        """Set the task mode, confirmed. Bounded retries: a GUI such as AXIS also switches modes
        (e.g. back to MANUAL after a program ends), so the mode can be taken between calls (J-028)."""
        for attempt in range(1, self.MODE_ATTEMPTS + 1):
            if self._poll().task_mode == mode:
                return
            self._cmd.mode(mode)
            self._ack(f"mode {TASK_MODE[mode]}")
            try:
                self._wait(lambda s: s.task_mode == mode, 1.0, f"mode {TASK_MODE[mode]}")
                return
            except GatewayError:
                self.log("mode_contention", wanted=TASK_MODE[mode], attempt=attempt)
        raise GatewayError("timeout", f"could not hold mode {TASK_MODE[mode]} after {self.MODE_ATTEMPTS} "
                           "attempts (another client keeps switching modes)", 504)

    def _send_mdi(self, command, timeout_s):
        """Send one MDI line in MDI mode. Returns (rcs, seq0). If another client took the mode away
        before the line was accepted, the attempt is discarded and retried (J-028)."""
        for attempt in range(1, self.MODE_ATTEMPTS + 1):
            self._set_mode(linuxcnc.MODE_MDI)
            seq0 = self._current_seq()
            self._cmd.mdi(command)
            r = self._cmd.wait_complete(timeout_s)
            if r == linuxcnc.RCS_ERROR and self._poll().task_mode != linuxcnc.MODE_MDI:
                self.log("mdi_mode_lost", command=command, attempt=attempt)
                continue
            return r, seq0
        raise GatewayError("timeout", f"MDI '{command}': mode kept being switched away", 504)

    def _halcmd(self, *args):
        try:
            p = subprocess.run(["halcmd", *args], capture_output=True, text=True,
                               timeout=self.t["halcmd"])
        except subprocess.TimeoutExpired:
            raise GatewayError("timeout", f"halcmd {' '.join(args)} timed out", 504)
        if p.returncode != 0:
            raise GatewayError("hal_error", f"halcmd {' '.join(args)} failed: {p.stderr.strip()}", 500)
        return p.stdout.strip()

    # ------------------------------------------------------------------ machine
    def enable(self):
        """E-stop reset -> machine ON -> home all joints. Each step confirmed."""
        with self._cmd_lock:
            self._require_connected()
            if self._sim["ext_estop_pressed"]:
                raise GatewayError("ext_estop_pressed", "external e-stop is pressed; release it first", 409)
            s = self._poll()
            if s.task_state == linuxcnc.STATE_ESTOP:
                self._cmd.state(linuxcnc.STATE_ESTOP_RESET)
                self._ack("estop reset")
                self._wait(lambda s: s.task_state == linuxcnc.STATE_ESTOP_RESET, self.t["command_ack"], "ESTOP_RESET")
            if self._poll().task_state != linuxcnc.STATE_ON:
                self._cmd.state(linuxcnc.STATE_ON)
                self._ack("machine on")
                self._wait(lambda s: s.task_state == linuxcnc.STATE_ON, self.t["command_ack"], "machine ON")
            if not all(self._poll().homed[:3]):
                self._set_mode(linuxcnc.MODE_MANUAL)
                self._cmd.home(-1)
                self._ack("home all")
                self._wait(lambda s: all(s.homed[:3]), self.t["home"], "all joints homed")
            self._set_mode(linuxcnc.MODE_MDI)
            self.log("machine_enabled")
            return self._machine_summary()

    def estop(self, source="api"):
        with self._cmd_lock:
            self._require_connected()
            with self._state_lock:
                if self._run and self._run["state"] == RUN_ACTIVE:
                    self._run["abort_requested"] = True
                    self._run["reason"] = f"e-stop ({source})"
            self._cmd.state(linuxcnc.STATE_ESTOP)
            self._ack("estop")
            self._wait(lambda s: s.task_state == linuxcnc.STATE_ESTOP, self.t["command_ack"], "ESTOP state")
            self.log("estop", source=source)
            return self._machine_summary()

    def _machine_summary(self):
        s = self._poll()
        return {"task_state": TASK_STATE.get(s.task_state), "estop": bool(s.estop),
                "all_homed": all(s.homed[:3]), "task_mode": TASK_MODE.get(s.task_mode)}

    # ------------------------------------------------------------------ MDI
    def mdi(self, command, timeout_s=None):
        timeout_s = float(timeout_s or self.t["mdi"])
        if not isinstance(command, str) or not command.strip():
            raise GatewayError("invalid_request", "command must be a non-empty string", 400)
        if len(command) > self.cfg["limits"]["mdi_max_len"] or _MDI_FORBIDDEN.search(command):
            raise GatewayError("invalid_request", "command too long or contains line breaks", 400)
        with self._cmd_lock:
            self._require_ready()
            t0 = time.monotonic()
            r, seq0 = self._send_mdi(command, timeout_s)
            try:
                self._wait(lambda s: s.interp_state == linuxcnc.INTERP_IDLE,
                           max(0.5, timeout_s - (time.monotonic() - t0)), "MDI completion")
            except GatewayError:
                self._cmd.abort()
                self.log("mdi_timeout", command=command, timeout_s=timeout_s)
                raise GatewayError("timeout", f"MDI '{command}' did not finish within {timeout_s}s; aborted", 504)
            time.sleep(0.05)   # let task post any trailing error message
            self.drain_errors()
            msgs = self.messages_since(seq0)
            errors = [m["text"] for m in msgs if m["is_error"]]
            s = self._poll()
            result = {"command": command, "duration_s": round(time.monotonic() - t0, 3),
                      "errors": errors, "messages": [m["text"] for m in msgs if not m["is_error"]],
                      "rcs_status": r, "position_machine_mm": _r(s.actual_position[:3])}
            self.log("mdi", **result)
            if errors or r == linuxcnc.RCS_ERROR:
                raise GatewayError("mdi_failed", f"MDI '{command}' failed: {'; '.join(errors) or 'RCS_ERROR'}",
                                   409, result)
            return result

    # ------------------------------------------------------------------ programs
    def resolve_program(self, rel):
        if not isinstance(rel, str) or not rel or rel.startswith("/") or ".." in rel.split("/"):
            raise GatewayError("invalid_request", "program must be a relative path inside programs/", 400)
        if not rel.endswith(".ngc"):
            raise GatewayError("invalid_request", "program must be a .ngc file", 400)
        path = os.path.realpath(os.path.join(self.programs_dir, rel))
        if not path.startswith(self.programs_dir + os.sep):
            raise GatewayError("invalid_request", "program path escapes programs/", 400)
        if not os.path.isfile(path):
            raise GatewayError("not_found", f"program '{rel}' not found", 404)
        return path

    def upload_program(self, name, content):
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_\-]{1,64}\.ngc", name):
            raise GatewayError("invalid_request", "name must match [A-Za-z0-9_-]{1,64}.ngc", 400)
        if not isinstance(content, str) or not content.strip() or len(content) > 256 * 1024:
            raise GatewayError("invalid_request", "content must be non-empty text <= 256 KiB", 400)
        d = os.path.join(self.programs_dir, "jobs")
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, name), "w") as f:
            f.write(content if content.endswith("\n") else content + "\n")
        self.log("program_uploaded", name=name, bytes=len(content))
        return {"program": f"jobs/{name}", "bytes": len(content)}

    def validate_program(self, rel, require_end_marker=True):
        path = self.resolve_program(rel)
        snap = self.snapshot()
        var = {}
        if snap.get("connected"):
            off = snap["offsets"]
            if abs(off["rotation_xy_deg"]) > 1e-9:
                raise GatewayError("unsupported", "validation requires XY rotation = 0", 409)
            # Seed the interpreter with the LIVE G54 and G92 offsets (the .var file is only
            # written by LinuxCNC at shutdown, so it may be stale).
            if off["g5x_index"] != 1:
                raise GatewayError("unsupported", "validation supports G54 only", 409)
            var.update({5220: 1.0, 5221: off["g5x_mm"][0], 5222: off["g5x_mm"][1], 5223: off["g5x_mm"][2],
                        5211: off["g92_mm"][0], 5212: off["g92_mm"][1], 5213: off["g92_mm"][2]})
        t0 = time.monotonic()
        try:
            rc, out, canon = validate_mod.run_rs274(path, self.cfg["ini_file"], self.tool_table_file,
                                                    var, self.t["validate"])
        except subprocess.TimeoutExpired:
            raise GatewayError("timeout", f"interpreter validation exceeded {self.t['validate']}s "
                                          "(infinite loop?)", 504)
        analysis = validate_mod.analyse_canon(canon, self.limits, self.end_marker)
        errors = validate_mod.interpreter_errors(out) if rc != 0 else []
        if rc != 0 and not errors:
            errors = [f"rs274 exited with code {rc}"]
        problems = list(errors)
        if analysis["limit_violations"]:
            problems.append(f"{len(analysis['limit_violations'])} move(s) exceed soft limits")
        if not analysis["units_mm"]:
            problems.append("program switches to inch units; cell programs must be metric (G21)")
        if require_end_marker and rc == 0 and not analysis["end_marker_reached"]:
            problems.append("program never reaches o<cnc_end> call (completion marker missing)")
        result = {"program": rel, "valid": not problems, "problems": problems,
                  "interpreter": "rs274 standalone (LinuxCNC 2.9 rs274ngc interpreter, canonical output)",
                  "interpreter_exit_code": rc, "interpreter_errors": errors,
                  "offsets_used": {"g54_mm": [var.get(5221), var.get(5222), var.get(5223)]} if var else None,
                  "duration_s": round(time.monotonic() - t0, 3), **analysis}
        self.log("program_validated", program=rel, valid=result["valid"], problems=problems)
        return result

    def run_program(self, rel, timeout_s=None):
        timeout_s = float(timeout_s or self.t["program_default"])
        path = self.resolve_program(rel)
        with self._cmd_lock:
            self._require_ready()
            self._reset_run_status()
            self._set_mode(linuxcnc.MODE_AUTO)
            self._cmd.program_open(path)
            self._ack("program_open", self.t["program_load"])
            self._wait(lambda s: os.path.realpath(s.file) == path, self.t["program_load"], "program loaded")
            seq0 = self._current_seq()
            run = {"run_id": uuid.uuid4().hex[:12], "program": rel, "state": RUN_ACTIVE,
                   "started": time.time(), "_t0": time.monotonic(), "ended": None, "duration_s": None,
                   "timeout_s": timeout_s, "paused_s": 0.0, "_pause_t": None,
                   "messages": [], "errors": [], "fault_code": None, "reason": None,
                   "abort_requested": False, "end_marker_seen": False, "seen_active": False,
                   "final_position_machine_mm": None, "final_task_state": None,
                   "completion_source": None, "status_fault_code": 0, "probe_z_work_mm": None,
                   "_starting": True}
            with self._state_lock:
                self._run = run
                self._runs[run["run_id"]] = run
                while len(self._runs) > 50:
                    self._runs.popitem(last=False)
            # Start and confirm it (retries AUTO_RUN if another client took the mode, J-036).
            try:
                self._start_run(run)
            except GatewayError as e:
                with self._state_lock:
                    if run["state"] == RUN_ACTIVE:
                        self._cmd.abort()
                        self._finish_run(run, "FAILED", f"program start failed: {e}")
                raise
            finally:
                with self._state_lock:
                    run["_starting"] = False
                    run["seen_active"] = run["seen_active"] or self._cstat.interp_state != linuxcnc.INTERP_IDLE
            self.log("program_started", run_id=run["run_id"], program=rel, timeout_s=timeout_s)
            return self.run_view(run)

    def _start_run(self, run):
        """AUTO_RUN and confirm the start (command lock held). No wait_complete() after a successful AUTO_RUN:
        it blocks until the whole program finishes (J-007); the start is confirmed from interpreter state.
        AXIS switches to MANUAL when it notices the interpreter went idle in AUTO (axis.tcl update_state) and can
        notice late: between our mode change and AUTO_RUN. LinuxCNC then refuses the run. Retry only when the
        program provably never started: interpreter idle, mode lost, no completion marker or fault code
        (J-036, like J-028 for MDI)."""
        def no_evidence(s):
            return (not run["end_marker_seen"]
                    and (self._end_pin is None or int(s.dout[self._end_pin]) == 0)
                    and (self._fault_ao is None or float(s.aout[self._fault_ao]) < 0.5))
        for attempt in range(1, self.MODE_ATTEMPTS + 1):
            if attempt > 1:
                self._set_mode(linuxcnc.MODE_AUTO)
            self._cmd.auto(linuxcnc.AUTO_RUN, 0)
            try:
                s = self._wait(lambda s: s.interp_state != linuxcnc.INTERP_IDLE or run["state"] != RUN_ACTIVE
                               or s.task_mode != linuxcnc.MODE_AUTO, self.t["command_ack"], "program start")
            except GatewayError:
                with self._state_lock:
                    if run["state"] == RUN_ACTIVE and not run["errors"]:
                        self._cmd.abort()   # never leave a late-starting program unsupervised
                        self._finish_run(run, "FAILED", "program did not start")
                return
            if not (s.interp_state == linuxcnc.INTERP_IDLE and s.task_mode != linuxcnc.MODE_AUTO and no_evidence(s)):
                return
            # Mode lost. Our AUTO_RUN may still be queued: let LinuxCNC process (refuse) it and let the drain
            # thread (10 ms) collect the refusal, so that error is discarded with this attempt and not
            # attributed to the retried run.
            self._cmd.wait_complete(self.t["command_ack"])
            time.sleep(0.05)
            s = self._poll()
            with self._state_lock:
                if (run["state"] != RUN_ACTIVE or run["seen_active"] or s.interp_state != linuxcnc.INTERP_IDLE
                        or not no_evidence(s)):
                    return          # it started (or ended) after all: never start a second time
                dropped, run["errors"], run["messages"] = run["errors"], [], []
            self.log("mode_contention", wanted="AUTO", attempt=attempt, during="program start",
                     mode_now=TASK_MODE.get(s.task_mode), discarded_errors=dropped)
        with self._state_lock:
            if run["state"] == RUN_ACTIVE:
                self._finish_run(run, "FAILED", f"program did not start: could not hold mode AUTO after "
                                 f"{self.MODE_ATTEMPTS} attempts (another client keeps switching modes)")

    PROBE_SENTINEL = -99999.0

    def _reset_run_status(self):
        """Clear the run-status outputs (io_map status_outputs/status_analog) before a run; confirmed."""
        cmds = []
        if self._end_pin is not None:
            cmds.append(f"M65 P{self._end_pin}")
        if self._fault_ao is not None:
            cmds.append(f"M68 E{self._fault_ao} Q0")
        if self._probe_ao is not None:
            cmds.append(f"M68 E{self._probe_ao} Q{self.PROBE_SENTINEL}")
        if not cmds:
            return
        for c in cmds:
            r, _ = self._send_mdi(c, self.t["command_ack"])
            if r == linuxcnc.RCS_ERROR:
                raise GatewayError("command_rejected", f"run-status reset '{c}' rejected", 409)
        self._wait(lambda s: s.interp_state == linuxcnc.INTERP_IDLE
                   and (self._end_pin is None or int(s.dout[self._end_pin]) == 0)
                   and (self._fault_ao is None or abs(s.aout[self._fault_ao]) < 1e-9)
                   and (self._probe_ao is None or s.aout[self._probe_ao] == self.PROBE_SENTINEL),
                   self.t["io_confirm"], "run-status outputs reset")

    def _update_run(self, run, s):
        """Called by the monitor (state lock held) while a run is active."""
        now = time.monotonic()
        if s.interp_state != linuxcnc.INTERP_IDLE:
            run["seen_active"] = True
        if s.paused or s.interp_state == linuxcnc.INTERP_PAUSED:
            run["_pause_t"] = run["_pause_t"] or now
        elif run["_pause_t"]:
            run["paused_s"] += now - run["_pause_t"]
            run["_pause_t"] = None
        if s.task_state != linuxcnc.STATE_ON:
            self._finish_run(run, "ESTOPPED", run["reason"] or
                             f"machine left ON state ({TASK_STATE.get(s.task_state)}) during run", s)
            return
        active_s = now - run["_t0"] - run["paused_s"] - ((now - run["_pause_t"]) if run["_pause_t"] else 0)
        if active_s > run["timeout_s"]:
            run["abort_requested"] = True
            self._mon_cmd.abort()
            self._finish_run(run, "TIMEOUT", f"run exceeded {run['timeout_s']}s; gateway aborted it", s)
            return
        # While run_program is still starting the run (it may retry AUTO_RUN, J-036), a run that was never seen
        # active is only over with evidence: completion marker, fault code or abort. Errors alone are no evidence
        # (a refused AUTO_RUN is retried). The old fixed 0.5 s window misread such starts as "stopped without
        # reaching the completion marker".
        if s.interp_state == linuxcnc.INTERP_IDLE and not run["seen_active"] and run["_starting"]:
            evidence = (run["end_marker_seen"] or run["abort_requested"]
                        or (self._end_pin is not None and int(s.dout[self._end_pin]) == 1)
                        or (self._fault_ao is not None and float(s.aout[self._fault_ao]) > 0.5))
            if not evidence:
                return
        if s.interp_state == linuxcnc.INTERP_IDLE:
            # Outcome from the run-status OUTPUTS (readable by every client); messages only add detail,
            # because a GUI may have consumed them from the single-consumer channel (J-027).
            # (No drain here: the monitor holds _state_lock and drained just before calling us.)
            end_flag = self._end_pin is not None and int(s.dout[self._end_pin]) == 1
            code = float(s.aout[self._fault_ao]) if self._fault_ao is not None else 0.0
            if self._probe_ao is not None and s.aout[self._probe_ao] != self.PROBE_SENTINEL:
                run["probe_z_work_mm"] = _r([s.aout[self._probe_ao]])[0]
            if code > 0.5:
                run["status_fault_code"] = int(round(code))
                run["fault_code"] = run["fault_code"] or self.iomap.fault_name(code)
            if run["errors"] or code > 0.5:
                self._finish_run(run, "FAILED", run["errors"][0] if run["errors"]
                                 else f"fault {run['fault_code']} (from status output; message not received)", s)
            elif run["abort_requested"]:
                self._finish_run(run, "ABORTED", run["reason"] or "abort requested", s)
            elif end_flag or run["end_marker_seen"]:
                run["completion_source"] = "status_output" if end_flag else "message"
                self._finish_run(run, "COMPLETED", None, s)
            else:
                self._finish_run(run, "ABORTED",
                                 "program stopped without reaching the completion marker "
                                 "(error text may have been read by another client, e.g. AXIS)", s)

    def _finish_run(self, run, state, reason, s=None):
        run["state"] = state
        run["reason"] = reason
        run["ended"] = time.time()
        run["duration_s"] = round(run["ended"] - run["started"], 3)
        if s is not None:
            run["final_position_machine_mm"] = _r(s.actual_position[:3])
            run["final_task_state"] = TASK_STATE.get(s.task_state)
            run["final_line"] = s.motion_line
        self.log("program_finished", run_id=run["run_id"], program=run["program"], state=state,
                 reason=reason, fault_code=run["fault_code"], duration_s=run["duration_s"])

    def run_view(self, run):
        with self._state_lock:
            return {k: v for k, v in run.items() if not k.startswith("_")}

    def get_run(self, run_id=None):
        with self._state_lock:
            run = self._run if run_id is None else self._runs.get(run_id)
        if run is None:
            raise GatewayError("not_found", "no such run", 404)
        return self.run_view(run)

    def abort(self, reason="abort requested via API"):
        with self._cmd_lock:
            self._require_connected()
            with self._state_lock:
                if self._run and self._run["state"] == RUN_ACTIVE:
                    self._run["abort_requested"] = True
                    self._run["reason"] = reason
            self._cmd.abort()
            self._ack("abort")
            self._wait(lambda s: s.interp_state == linuxcnc.INTERP_IDLE, self.t["command_ack"], "interpreter idle")
            self.log("abort", reason=reason)
            # give the monitor a cycle to close the run record
            time.sleep(2.0 / float(self.cfg["monitor_hz"]))
            return {"interp_state": "IDLE", "run": self.get_run() if self._run else None}

    def pause(self):
        with self._cmd_lock:
            self._require_connected()
            if not self._run_active():
                raise GatewayError("not_running", "no program is running", 409)
            # No wait_complete(): while AUTO_RUN executes, task status stays RCS_EXEC, so the
            # pause command never reads as DONE (DEV_JOURNAL J-009). Confirm from stat.paused.
            self._cmd.auto(linuxcnc.AUTO_PAUSE)
            self._wait(lambda s: s.paused, self.t["command_ack"], "paused")
            self.log("pause")
            return {"paused": True}

    def resume(self):
        with self._cmd_lock:
            self._require_connected()
            if not self._poll().paused:
                raise GatewayError("not_paused", "program is not paused", 409)
            self._cmd.auto(linuxcnc.AUTO_RESUME)
            self._wait(lambda s: not s.paused, self.t["command_ack"], "resumed")
            self.log("resume")
            return {"paused": False}

    # ------------------------------------------------------------------ offsets
    @staticmethod
    def _num(v, name, lo=None, hi=None):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise GatewayError("invalid_request", f"{name} must be a finite number", 400)
        if (lo is not None and v < lo) or (hi is not None and v > hi):
            raise GatewayError("invalid_request", f"{name}={v} outside [{lo}, {hi}]", 400)
        return float(v)

    def offsets(self):
        snap = self.snapshot()
        if not snap.get("connected"):
            raise GatewayError("controller_unavailable", snap.get("reason", "not connected"), 503)
        return {"offsets": snap["offsets"], "tool": snap["tool"]}

    def set_work_offset(self, x, y, z):
        """Write G54 with G10 L2 P1 and confirm by reading stat.g5x_offset back."""
        lim = self.cfg["limits"]["work_offset_abs_mm"]
        x, y, z = (self._num(v, n, -lim, lim) for v, n in ((x, "x"), (y, "y"), (z, "z")))
        with self._cmd_lock:
            before = list(self._poll().g5x_offset[:3])
            self.mdi(f"G10 L2 P1 X{x:.4f} Y{y:.4f} Z{z:.4f}")
            self.mdi("G54")   # make G54 active so the change can be confirmed from stat
            s = self._wait(lambda s: s.g5x_index == 1 and all(
                abs(a - b) < 1e-4 for a, b in zip(s.g5x_offset[:3], (x, y, z))),
                self.t["command_ack"], "G54 offset read-back")
            result = {"coordinate_system": "G54", "before_mm": _r(before), "after_mm": _r(s.g5x_offset[:3])}
            self.log("work_offset_set", **result)
            return result

    def set_tool(self, tool, radius_mm=None, length_mm=None):
        if isinstance(tool, bool) or not isinstance(tool, int) or tool <= 0:
            raise GatewayError("invalid_request", "tool must be a positive integer", 400)
        if radius_mm is None and length_mm is None:
            raise GatewayError("invalid_request", "give radius_mm and/or length_mm", 400)
        words = ""
        if radius_mm is not None:
            radius_mm = self._num(radius_mm, "radius_mm", *self.cfg["limits"]["tool_radius_mm"])
            words += f" R{radius_mm:.4f}"
        if length_mm is not None:
            length_mm = self._num(length_mm, "length_mm", *self.cfg["limits"]["tool_length_mm"])
            words += f" Z{length_mm:.4f}"
        with self._cmd_lock:
            snap_tools = {t["tool"]: t for t in self._tool_table(self._poll())}
            if tool not in snap_tools:
                raise GatewayError("not_found", f"tool {tool} not in tool table", 404)
            before = snap_tools[tool]
            self.mdi(f"G10 L1 P{tool}{words}")

            def ok(s):
                t = {e["tool"]: e for e in self._tool_table(s)}.get(tool)
                return t and (radius_mm is None or abs(t["diameter_mm"] - 2 * radius_mm) < 1e-4) and \
                    (length_mm is None or abs(t["length_mm"] - length_mm) < 1e-4)
            s = self._wait(ok, self.t["command_ack"], "tool table read-back")
            after = {e["tool"]: e for e in self._tool_table(s)}[tool]
            result = {"tool": tool, "before": before, "after": after}
            self.log("tool_offset_set", **result)
            return result

    # ------------------------------------------------------------------ I/O
    def _pin(self, kind, name):
        try:
            return self.iomap.output_pin(name) if kind == "output" else self.iomap.input_pin(name)
        except IoMapError as e:
            raise GatewayError("unknown_io", str(e), 400)

    def set_output(self, name, value):
        pin = self._pin("output", name)
        if value not in (0, 1, True, False):
            raise GatewayError("invalid_request", "value must be 0 or 1", 400)
        value = int(value)
        with self._cmd_lock:
            self.mdi(f"{'M64' if value else 'M65'} P{pin}")
            self._wait(lambda s: int(s.dout[pin]) == value, self.t["io_confirm"], f"output {name}={value}")
            self.log("output_set", name=name, pin=pin, value=value)
            return {"name": name, "pin": pin, "value": value, "confirmed": True}

    def set_inputs(self, values):
        """World-side sensors -> LinuxCNC digital inputs (simulation endpoint)."""
        if not isinstance(values, dict) or not values:
            raise GatewayError("invalid_request", "inputs must be a non-empty object", 400)
        pins = {}
        for name, v in values.items():
            pins[name] = self._pin("input", name)
            if v not in (0, 1, True, False):
                raise GatewayError("invalid_request", f"{name}: value must be 0 or 1", 400)
        self._require_connected()
        with self._io_lock:
            for name, v in values.items():
                self._halcmd("sets", f"cnc-in-{name}", str(int(v)))
            self._wait(lambda s: all(int(s.din[pins[n]]) == int(v) for n, v in values.items()),
                       self.t["io_confirm"], "input read-back", st=self._iostat)
        result = {n: int(v) for n, v in values.items()}
        self.log("inputs_set", **result)
        return {"inputs": result, "confirmed": True}

    # ------------------------------------------------------------------ simulation hooks
    def set_ext_estop(self, pressed):
        """Simulated external e-stop button in the HAL enable chain (not a safety system)."""
        if not isinstance(pressed, bool):
            raise GatewayError("invalid_request", "pressed must be true/false", 400)
        self._require_connected()
        with self._state_lock:
            if pressed and self._run and self._run["state"] == RUN_ACTIVE:
                self._run["reason"] = "external e-stop pressed"
        with self._io_lock:
            self._halcmd("sets", "cnc-estop-ok", "0" if pressed else "1")
            self._sim["ext_estop_pressed"] = pressed
            if pressed:
                self._wait(lambda s: s.task_state == linuxcnc.STATE_ESTOP, self.t["command_ack"],
                           "LinuxCNC to enter ESTOP from HAL chain", st=self._iostat)
            state = TASK_STATE.get(self._poll(self._iostat).task_state)
        self.log("ext_estop", pressed=pressed)
        return {"pressed": pressed, "task_state": state}

    def set_probe_surface(self, z_machine_mm):
        """Tell the HAL probe comparator where the true stock top is (tool-tip machine Z).

        The comparator sees spindle-nose Z (joint.2.pos-fb), so we add the probe tool length.
        None = no surface (probe can never trip).
        """
        self._require_connected()
        probe_tool = int(self.cfg["probe_tool"])
        if z_machine_mm is None:
            threshold = -10000.0
        else:
            z_machine_mm = self._num(z_machine_mm, "z_machine_mm", *self.limits["Z"])
            with self._io_lock:
                tools = {t["tool"]: t for t in self._tool_table(self._poll(self._iostat))}
            if probe_tool not in tools:
                raise GatewayError("not_found", f"probe tool T{probe_tool} not in tool table", 409)
            threshold = z_machine_mm + tools[probe_tool]["length_mm"]
        self._halcmd("setp", "cnc_probe.in1", f"{threshold:.6f}")
        readback = float(self._halcmd("getp", "cnc_probe.in1"))
        if abs(readback - threshold) > 1e-6:
            raise GatewayError("hal_error", f"probe threshold read-back {readback} != {threshold}", 500)
        self._sim["probe_surface_z_machine_mm"] = z_machine_mm
        self.log("probe_surface_set", z_machine_mm=z_machine_mm, hal_threshold_joint_z=threshold)
        return {"z_machine_mm": z_machine_mm, "hal_threshold_joint_z": threshold}
