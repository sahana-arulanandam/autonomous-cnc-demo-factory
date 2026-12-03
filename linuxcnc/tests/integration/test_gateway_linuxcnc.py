"""INTEGRATION tests: real LinuxCNC 2.9.4 (simulation config) + real gateway over HTTP.

Nothing is mocked. Preconditions: scripts/start_linuxcnc.sh and scripts/start_gateway.sh.
Where a test needs the physical world (door/chuck sensors), the test itself plays the
world through the gateway's /io/inputs simulation endpoint (WorldResponder) - exactly
the role the Gazebo cell will take in Phase 3. LinuxCNC's M64/M66 logic is real.

Run:  python3 -m unittest -v tests/integration/test_gateway_linuxcnc.py
"""
import json
import os
import re
import threading
import time
import unittest
import urllib.error
import urllib.request

GW = os.environ.get("CNC_GATEWAY", "http://127.0.0.1:5200")
STOCK_TOP_MACHINE_Z = -160.0      # matches G54 Z in config/cnc_demo.var.default
DEFAULT_G54 = (-20.0, -15.0, -160.0)


def call(method, path, body=None, timeout=60):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(GW + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def ok(method, path, body=None, timeout=60):
    st, js = call(method, path, body, timeout)
    if st != 200 or not js["ok"]:
        raise AssertionError(f"{method} {path} -> {st} {js}")
    return js["result"]


def status():
    return ok("GET", "/status")


def wait_run(run_id, timeout):
    end = time.time() + timeout
    while time.time() < end:
        r = ok("GET", f"/program/run?run_id={run_id}")
        if r["state"] != "RUNNING":
            return r
        time.sleep(0.1)
    raise AssertionError(f"run {run_id} still RUNNING after {timeout}s")


def wait_for(pred, timeout, what):
    end = time.time() + timeout
    while time.time() < end:
        s = status()
        if pred(s):
            return s
        time.sleep(0.05)
    raise AssertionError(f"timeout waiting for {what}")


class WorldResponder(threading.Thread):
    """Plays door + chuck sensors in response to LinuxCNC outputs (test stand-in for Gazebo)."""

    def __init__(self, door_jammed=False, transit_s=0.3):
        super().__init__(daemon=True)
        self.door_jammed, self.transit_s = door_jammed, transit_s
        self.stop_evt = threading.Event()
        self.trace = []

    def run(self):
        while not self.stop_evt.is_set():
            s = status()
            out, inp = s["io"]["outputs"], s["io"]["inputs"]
            want = {}
            if not self.door_jammed:
                if out["door_open_req"] and not inp["door_is_open"]:
                    want.update(door_is_closed=0, door_is_open=1)
                elif not out["door_open_req"] and not inp["door_is_closed"]:
                    want.update(door_is_open=0, door_is_closed=1)
            elif out["door_open_req"] and inp["door_is_closed"]:
                want.update(door_is_closed=0)          # door leaves closed but never reaches open
            if out["chuck_clamp_req"] and not inp["chuck_clamped"]:
                want.update(chuck_released=0, chuck_clamped=1)
            elif not out["chuck_clamp_req"] and not inp["chuck_released"]:
                want.update(chuck_clamped=0, chuck_released=1)
            if want:
                time.sleep(self.transit_s)
                ok("POST", "/io/inputs", {"inputs": want})
                self.trace.append((round(time.time(), 2), want))
            time.sleep(0.05)

    def stop(self):
        self.stop_evt.set()
        self.join(timeout=3)


NOMINAL_INPUTS = {"door_is_open": 0, "door_is_closed": 1, "chuck_clamped": 0,
                  "chuck_released": 1, "part_present": 0}


class GatewayLinuxCNCIntegration(unittest.TestCase):
    def setUp(self):
        st, js = call("GET", "/health")
        if st != 200 or not js["result"]["controller_connected"]:
            self.skipTest("gateway/LinuxCNC not running")
        call("POST", "/sim/estop", {"pressed": False})
        s = status()
        if s["program"]["run_state"] == "RUNNING" or s["machine"]["interp_state"] != "IDLE":
            ok("POST", "/program/abort", {"reason": "test setUp"})
        ok("POST", "/machine/enable")
        ok("POST", "/io/inputs", {"inputs": NOMINAL_INPUTS})
        for name, v in status()["io"]["outputs"].items():
            if v:
                ok("POST", "/io/output", {"name": name, "value": 0})
        ok("POST", "/sim/probe_surface", {"z_machine_mm": None})
        # Isolation: the cell (camera/probe/feedback) changes G54 and the T1 radius at runtime.
        # These tests are written against the defaults, so set them explicitly (read back by the gateway).
        ok("POST", "/offsets/work", dict(zip(("x_mm", "y_mm", "z_mm"), DEFAULT_G54)))
        ok("POST", "/offsets/tool", {"tool": 1, "radius_mm": 3.0, "length_mm": 50.0})

    # ---------------------------------------------------------------- basics
    def test_01_status_reports_live_controller(self):
        s = status()
        self.assertTrue(s["connected"])
        self.assertEqual(s["machine"]["task_state"], "ON")
        self.assertTrue(s["machine"]["all_homed"])
        self.assertEqual(s["offsets"]["g5x_name"], "G54")
        self.assertEqual(set(s["io"]["inputs"]), set(NOMINAL_INPUTS))

    def test_02_mdi_motion_and_work_coordinates_match_interpreter(self):
        ok("POST", "/mdi", {"command": "T1 M6"})
        ok("POST", "/mdi", {"command": "G43 H1"})
        ok("POST", "/mdi", {"command": "G54 G0 X10 Y5 Z10"})
        s = status()
        # machine = work + G54 + tool length (50)
        self.assertEqual(s["position"]["machine_mm"], [-10.0, -10.0, -100.0])
        self.assertEqual(s["position"]["work_mm"], [10.0, 5.0, 10.0])
        # cross-check against LinuxCNC's own current-position parameters #5420-#5422
        r = ok("POST", "/mdi", {"command": "(DEBUG, POS #5420 #5421 #5422)"})
        nums = [float(x) for x in re.findall(r"-?\d+\.\d+", r["messages"][0])]
        self.assertEqual([round(n, 3) for n in nums], s["position"]["work_mm"])
        ok("POST", "/mdi", {"command": "G49"})
        ok("POST", "/mdi", {"command": "G53 G0 Z0"})

    def test_03_mdi_errors_are_reported_not_swallowed(self):
        st, js = call("POST", "/mdi", {"command": "G999"})
        self.assertEqual(st, 409)
        self.assertEqual(js["error"]["code"], "mdi_failed")
        self.assertIn("G-code out of range", js["error"]["message"])
        st, js = call("POST", "/mdi", {"command": ""})
        self.assertEqual(st, 400)
        st, js = call("POST", "/mdi", {"command": "G0 X1\nG0 X2"})
        self.assertEqual(st, 400)

    def test_04_soft_limit_violation_rejected_by_linuxcnc(self):
        x0 = status()["position"]["machine_mm"][0]
        st, js = call("POST", "/mdi", {"command": "G53 G0 X500"})
        self.assertEqual(st, 409)
        self.assertEqual(js["error"]["code"], "mdi_failed")
        self.assertEqual(status()["position"]["machine_mm"][0], x0)   # no motion

    # ---------------------------------------------------------------- validation
    def test_05_validate_good_program_with_real_interpreter(self):
        r = ok("POST", "/program/validate", {"program": "demo_rect_40x30.ngc"})
        self.assertTrue(r["valid"], r["problems"])
        self.assertTrue(r["end_marker_reached"])
        self.assertEqual(r["tools"], [1])
        # tool-centre path incl. G41 comp (r=3): X min = -15 + G54 X(-20) = -35
        self.assertAlmostEqual(r["joint_extents_mm"]["min"][0], -35.0, places=3)
        # deepest cut: work Z-2 + G54 Z(-160) + tool length 50 = -112
        self.assertAlmostEqual(r["joint_extents_mm"]["min"][2], -112.0, places=3)

    def test_06_validate_rejects_bad_programs(self):
        r = ok("POST", "/program/validate", {"program": "test/bad_syntax.ngc"})
        self.assertFalse(r["valid"])
        self.assertIn("G-code out of range", " ".join(r["interpreter_errors"]))
        st, js = call("POST", "/program/validate", {"program": "nope.ngc"})
        self.assertEqual(st, 404)
        st, js = call("POST", "/program/validate", {"program": "../config/cnc_demo.ini"})
        self.assertEqual(st, 400)
        ok("POST", "/program/upload", {"name": "it_limits.ngc",
                                       "content": "G21 G90\nG53 G0 X500\no<cnc_end> call\nM2\n"})
        r = ok("POST", "/program/validate", {"program": "jobs/it_limits.ngc"})
        self.assertFalse(r["valid"])
        self.assertEqual(r["limit_violations"][0]["axis"], "X")
        ok("POST", "/program/upload", {"name": "it_nomarker.ngc", "content": "G21 G90\nG0 X1\nM2\n"})
        r = ok("POST", "/program/validate", {"program": "jobs/it_nomarker.ngc"})
        self.assertFalse(r["valid"])
        self.assertIn("completion marker", " ".join(r["problems"]))

    # ---------------------------------------------------------------- I/O
    def test_07_digital_output_confirmed_from_controller(self):
        r = ok("POST", "/io/output", {"name": "cycle_active", "value": 1})
        self.assertTrue(r["confirmed"])
        self.assertEqual(status()["io"]["outputs"]["cycle_active"], 1)
        ok("POST", "/io/output", {"name": "cycle_active", "value": 0})
        self.assertEqual(status()["io"]["outputs"]["cycle_active"], 0)
        st, js = call("POST", "/io/output", {"name": "no_such_output", "value": 1})
        self.assertEqual((st, js["error"]["code"]), (400, "unknown_io"))

    def test_08_world_inputs_reach_linuxcnc(self):
        ok("POST", "/io/inputs", {"inputs": {"part_present": 1}})
        self.assertEqual(status()["io"]["inputs"]["part_present"], 1)
        st, _ = call("POST", "/io/inputs", {"inputs": {"part_present": 2}})
        self.assertEqual(st, 400)

    # ---------------------------------------------------------------- handshake
    def test_09_door_handshake_m64_m66_completes(self):
        w = WorldResponder()
        w.start()
        try:
            run = ok("POST", "/program/run", {"program": "test/door_cycle.ngc", "timeout_s": 30})
            r = wait_run(run["run_id"], 30)
        finally:
            w.stop()
        self.assertEqual(r["state"], "COMPLETED", r)
        self.assertTrue(r["end_marker_seen"])
        self.assertTrue(any(t[1].get("door_is_open") == 1 for t in w.trace), "world never opened door")
        self.assertEqual(status()["io"]["outputs"]["door_open_req"], 0)

    def test_10_door_jam_times_out_and_faults(self):
        w = WorldResponder(door_jammed=True)
        w.start()
        t0 = time.time()
        try:
            run = ok("POST", "/program/run", {"program": "test/door_cycle.ngc", "timeout_s": 30})
            r = wait_run(run["run_id"], 30)
        finally:
            w.stop()
        elapsed = time.time() - t0
        self.assertEqual(r["state"], "FAILED", r)
        self.assertEqual(r["fault_code"], "door_open_timeout")
        self.assertEqual(r["status_fault_code"], 1)   # M68 fault code really reached aout (J-032)
        self.assertFalse(r["end_marker_seen"])
        self.assertGreater(elapsed, 4.5)   # M66 Q5 from io_map.yaml timeouts_s.door
        self.assertLess(elapsed, 8.0)

    # ---------------------------------------------------------------- probing
    def test_11_g38_2_probe_contact(self):
        ok("POST", "/sim/probe_surface", {"z_machine_mm": STOCK_TOP_MACHINE_Z})
        run = ok("POST", "/program/run", {"program": "test/probe_stock.ngc", "timeout_s": 60})
        r = wait_run(run["run_id"], 60)
        self.assertEqual(r["state"], "COMPLETED", r)
        probe_msgs = [m["text"] for m in r["messages"] if "CNC_PROBE_Z=" in m["text"]]
        self.assertEqual(len(probe_msgs), 1)
        z = float(probe_msgs[0].split("=")[1])
        self.assertAlmostEqual(z, 0.0, delta=0.05)   # stock top == G54 Z0; error <= feed*servo period
        self.assertTrue(status()["probe"]["tripped"])

    def test_12_g38_2_probe_failure_stops_program(self):
        before = status()["offsets"]["g5x_mm"]
        run = ok("POST", "/program/run", {"program": "test/probe_stock.ngc", "timeout_s": 60})
        r = wait_run(run["run_id"], 60)
        self.assertEqual(r["state"], "FAILED", r)
        self.assertIn("G38.2 move finished without making contact", r["reason"])
        self.assertFalse(any("CNC_PROBE_Z=" in m["text"] for m in r["messages"]))
        self.assertEqual(status()["offsets"]["g5x_mm"], before)
        ok("POST", "/mdi", {"command": "G49"})
        ok("POST", "/mdi", {"command": "G53 G0 Z0"})

    # ---------------------------------------------------------------- offsets
    def test_13_g54_update_confirmed(self):
        r = ok("POST", "/offsets/work", {"x_mm": -19.5, "y_mm": -15.25, "z_mm": -160.1})
        self.assertEqual(r["after_mm"], [-19.5, -15.25, -160.1])
        self.assertEqual(status()["offsets"]["g5x_mm"], [-19.5, -15.25, -160.1])
        ok("POST", "/offsets/work", dict(zip(("x_mm", "y_mm", "z_mm"), DEFAULT_G54)))
        st, js = call("POST", "/offsets/work", {"x_mm": 9999, "y_mm": 0, "z_mm": 0})
        self.assertEqual(st, 400)
        st, js = call("POST", "/offsets/work", {"x_mm": float("nan"), "y_mm": 0, "z_mm": 0})
        self.assertEqual(st, 400)

    def test_14_tool_radius_update_confirmed(self):
        r = ok("POST", "/offsets/tool", {"tool": 1, "radius_mm": 2.98})
        self.assertAlmostEqual(r["after"]["diameter_mm"], 5.96, places=4)
        ok("POST", "/offsets/tool", {"tool": 1, "radius_mm": 3.0})
        st, _ = call("POST", "/offsets/tool", {"tool": 42, "radius_mm": 3.0})
        self.assertEqual(st, 404)

    # ---------------------------------------------------------------- run control / faults
    def test_15_abort_detected_and_no_completion_marker(self):
        run = ok("POST", "/program/run", {"program": "test/long_move.ngc", "timeout_s": 60})
        time.sleep(1.5)
        ok("POST", "/program/abort", {"reason": "integration test abort"})
        r = wait_run(run["run_id"], 5)
        self.assertEqual(r["state"], "ABORTED")
        self.assertFalse(r["end_marker_seen"])
        x = r["final_position_machine_mm"][0]
        self.assertTrue(0.0 < x < 60.0, x)

    def test_16_pause_holds_motion_and_resume_continues(self):
        run = ok("POST", "/program/run", {"program": "test/long_move.ngc", "timeout_s": 60})
        time.sleep(1.0)
        ok("POST", "/program/pause")
        time.sleep(0.5)   # decelerate
        x1 = status()["position"]["machine_mm"][0]
        time.sleep(1.0)
        self.assertEqual(status()["position"]["machine_mm"][0], x1)
        ok("POST", "/program/resume")
        time.sleep(1.0)
        self.assertGreater(status()["position"]["machine_mm"][0], x1)
        ok("POST", "/program/abort")
        self.assertEqual(wait_run(run["run_id"], 5)["state"], "ABORTED")

    def test_17_gateway_run_timeout_aborts_program(self):
        run = ok("POST", "/program/run", {"program": "test/long_move.ngc", "timeout_s": 2})
        r = wait_run(run["run_id"], 10)
        self.assertEqual(r["state"], "TIMEOUT")
        time.sleep(0.5)
        self.assertEqual(status()["machine"]["interp_state"], "IDLE")

    def test_18_commands_rejected_while_running(self):
        run = ok("POST", "/program/run", {"program": "test/long_move.ngc", "timeout_s": 60})
        st, js = call("POST", "/mdi", {"command": "G0 X0"})
        self.assertEqual((st, js["error"]["code"]), (409, "busy"))
        st, js = call("POST", "/program/run", {"program": "test/long_move.ngc"})
        self.assertEqual((st, js["error"]["code"]), (409, "busy"))
        ok("POST", "/program/abort")
        wait_run(run["run_id"], 5)

    def test_19_api_estop_during_run(self):
        run = ok("POST", "/program/run", {"program": "test/long_move.ngc", "timeout_s": 60})
        time.sleep(1.0)
        ok("POST", "/machine/estop")
        r = wait_run(run["run_id"], 5)
        self.assertEqual(r["state"], "ESTOPPED")
        st, js = call("POST", "/mdi", {"command": "G0 X0"})
        self.assertEqual((st, js["error"]["code"]), (409, "estop_active"))
        ok("POST", "/machine/enable")
        self.assertEqual(status()["machine"]["task_state"], "ON")

    def test_20_external_estop_via_hal_chain(self):
        r = ok("POST", "/sim/estop", {"pressed": True})
        self.assertEqual(r["task_state"], "ESTOP")
        st, js = call("POST", "/machine/enable")
        self.assertEqual((st, js["error"]["code"]), (409, "ext_estop_pressed"))
        ok("POST", "/sim/estop", {"pressed": False})
        ok("POST", "/machine/enable")
        self.assertEqual(status()["machine"]["task_state"], "ON")

    # ---------------------------------------------------------------- end-to-end program
    def test_21_demo_part_runs_and_matches_validated_extents(self):
        val = ok("POST", "/program/validate", {"program": "demo_rect_40x30.ngc"})
        lo, hi = [1e9] * 3, [-1e9] * 3
        w = WorldResponder()
        w.start()
        try:
            run = ok("POST", "/program/run", {"program": "demo_rect_40x30.ngc", "timeout_s": 120})
            while True:
                s = status()
                j = s["position"]["joints_mm"]
                lo = [min(a, b) for a, b in zip(lo, j)]
                hi = [max(a, b) for a, b in zip(hi, j)]
                if s["program"]["run_id"] == run["run_id"] and s["program"]["run_state"] != "RUNNING":
                    break
                time.sleep(0.02)
            r = wait_run(run["run_id"], 5)
        finally:
            w.stop()
        self.assertEqual(r["state"], "COMPLETED", r)
        s = status()
        self.assertEqual(s["io"]["inputs"]["chuck_clamped"], 1)
        self.assertEqual(s["io"]["outputs"]["cycle_active"], 0)
        # Observed controller feedback vs interpreter-predicted extents. X/Y minima are
        # rapid-move endpoints so they must match closely; arcs use conservative bounds.
        self.assertAlmostEqual(lo[0], val["joint_extents_mm"]["min"][0], delta=0.5)
        self.assertAlmostEqual(lo[2], val["joint_extents_mm"]["min"][2], delta=0.5)
        ok("POST", "/io/output", {"name": "chuck_clamp_req", "value": 0})

    def test_22_validation_never_touches_live_tool_data(self):
        """Regression J-012/J-013: rs274 must not rewrite ~/.tool.mmap, which milltask maps shared.
        The old behaviour truncated it to 0 bytes for ~0.5 ms per run; milltask then died of SIGBUS
        (reproduced: 61 s / 179 runs). Same inode, size and mtime after several validations."""
        path = os.path.expanduser("~/.tool.mmap")
        before = os.stat(path)
        for _ in range(5):
            ok("POST", "/program/validate", {"program": "test/short_move.ngc"})
        after = os.stat(path)
        self.assertEqual((before.st_ino, before.st_size, before.st_mtime_ns),
                         (after.st_ino, after.st_size, after.st_mtime_ns))

    def test_23_run_status_outputs_decide_outcome(self):
        """J-027: completion and fault codes come from status outputs (stat.dout/aout), which a GUI such
        as AXIS cannot consume, not only from the single-consumer message channel."""
        r = ok("POST", "/program/run", {"program": "test/short_move.ngc"})
        run = wait_run(r["run_id"], 30)
        self.assertEqual(run["state"], "COMPLETED")
        self.assertEqual(run["completion_source"], "status_output")
        imap = ok("GET", "/io/map")
        self.assertIn("program_end", imap["status_outputs"])
        self.assertEqual(imap["fault_codes"]["door_open_timeout"], 1)

    def test_24_fault_code_survives_a_competing_message_consumer(self):
        """J-032: with a GUI (AXIS) reading the single-consumer message channel, a door jam must still be
        reported as FAILED door_open_timeout from the fault_code status output. The competing consumer is a
        separate NML client process (test stand-in for AXIS); it does not touch gateway code."""
        import subprocess
        thief = subprocess.Popen(["python3", "-c",
                                  "import linuxcnc,time\ne=linuxcnc.error_channel()\n"
                                  "end=time.time()+20\nwhile time.time()<end:\n  e.poll(); time.sleep(0.0005)"])
        w = WorldResponder(door_jammed=True)
        w.start()
        try:
            time.sleep(0.5)
            run = ok("POST", "/program/run", {"program": "test/door_cycle.ngc", "timeout_s": 30})
            r = wait_run(run["run_id"], 30)
        finally:
            w.stop()
            thief.kill()
            thief.wait()
        self.assertEqual(r["state"], "FAILED", r)
        self.assertEqual(r["status_fault_code"], 1, r)
        self.assertEqual(r["fault_code"], "door_open_timeout", r)


if __name__ == "__main__":
    unittest.main(verbosity=2)
