"""Program validation with LinuxCNC's own interpreter run standalone (rs274).

rs274 links the same rs274ngc interpreter library that milltask uses. It runs the
program with canonical-command output instead of motion. We then post-process its
canonical output (NOT the G-code) to compute joint-space travel extents and check
them against the INI soft limits.

Limitations (documented in docs/GATEWAY_API.md):
  * Probe moves end at their programmed end point (no contact simulation).
  * M66 inputs are not live; the interpreter takes the no-timeout branch.
  * Arc extents use the full circle's bounding box (conservative).
  * XY rotation of the coordinate system must be 0.
"""
import math
import os
import re
import subprocess
import tempfile

_NUM = r"(-?\d+(?:\.\d+)?)"
_RE_LINE = re.compile(r"^\s*\d+\s+N\.+\s+([A-Z0-9_]+)\((.*)\)\s*$")


def _floats(argstr):
    return [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?", argstr)]


def analyse_canon(text, limits, end_marker):
    """Return dict with joint extents, limit violations, tools, messages.

    limits: {"X": (min,max), "Y": (...), "Z": (...)} in machine (joint) mm.
    Machine/joint position = canon position + G5x offset + G92 offset + tool length offset.
    """
    g5x = [0.0, 0.0, 0.0]
    g92 = [0.0, 0.0, 0.0]
    tlo = [0.0, 0.0, 0.0]
    rotation = 0.0
    units_mm = True
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    tools, messages, motions = [], [], 0
    violations = []

    def visit(p, src):
        m = [p[i] + g5x[i] + g92[i] + tlo[i] for i in range(3)]
        for i, ax in enumerate("XYZ"):
            lo[i] = min(lo[i], m[i])
            hi[i] = max(hi[i], m[i])
            amin, amax = limits[ax]
            if not (amin - 1e-6 <= m[i] <= amax + 1e-6) and len(violations) < 20:
                violations.append({"axis": ax, "machine_mm": round(m[i], 4),
                                   "limit": [amin, amax], "canon": src})

    for raw in text.splitlines():
        mt = _RE_LINE.match(raw)
        if not mt:
            continue
        name, args = mt.group(1), mt.group(2)
        if name == "USE_LENGTH_UNITS":
            units_mm = "MM" in args
        elif name == "SET_G5X_OFFSET":
            v = _floats(args)
            g5x = v[1:4]
        elif name == "SET_G92_OFFSET":
            g92 = _floats(args)[0:3]
        elif name == "SET_XY_ROTATION":
            rotation = _floats(args)[0]
        elif name == "USE_TOOL_LENGTH_OFFSET":
            tlo = _floats(args)[0:3]
        elif name == "SELECT_TOOL":
            tools.append(int(_floats(args)[0]))
        elif name == "MESSAGE":
            messages.append(args.strip().strip('"').strip())
        elif name in ("STRAIGHT_TRAVERSE", "STRAIGHT_FEED", "STRAIGHT_PROBE"):
            v = _floats(args)
            motions += 1
            visit(v[0:3], f"{name}({args})")
        elif name == "ARC_FEED":
            # ARC_FEED(first_end, second_end, first_axis, second_axis, rotation, axis_end, ...)
            # XY plane assumed (G17): first=X, second=Y, axis=Z
            v = _floats(args)
            motions += 1
            cx, cy, z = v[2], v[3], v[5]
            r = math.hypot(v[0] - cx, v[1] - cy)
            for px, py in ((cx - r, cy - r), (cx + r, cy + r), (v[0], v[1])):
                visit([px, py, z], f"{name}({args})")

    extents = None
    if motions:
        extents = {"min": [round(x, 4) for x in lo], "max": [round(x, 4) for x in hi]}
    return {
        "units_mm": units_mm,
        "xy_rotation": rotation,
        "motion_commands": motions,
        "tools": sorted(set(tools)),
        "messages": messages,
        "end_marker_reached": any(end_marker in m for m in messages),
        "joint_extents_mm": extents,
        "limit_violations": violations,
    }


def run_rs274(program_path, ini_path, tool_table, var_values, timeout_s):
    """Run rs274 standalone. var_values: {param_number: value} seeded into a temp .var.

    Returns (returncode, stderr_text, canon_text). Raises subprocess.TimeoutExpired.
    """
    with tempfile.TemporaryDirectory(prefix="cnc_validate_") as td:
        var = os.path.join(td, "validate.var")
        with open(var, "w") as f:
            for k in sorted(var_values):
                f.write(f"{k}\t{var_values[k]:.6f}\n")
        canon = os.path.join(td, "canon.out")
        p = subprocess.run(
            ["rs274", "-i", ini_path, "-t", tool_table, "-v", var, "-g", program_path, canon],
            cwd=os.path.dirname(ini_path), capture_output=True, text=True, timeout=timeout_s,
            # HOME=temp dir: rs274 shares libtooldata with milltask and would otherwise rewrite
            # the LIVE controller's ~/.tool.mmap (DEV_JOURNAL J-012).
            env={**{k: v for k, v in os.environ.items() if k != "DISPLAY"}, "HOME": td})
        canon_text = ""
        if os.path.exists(canon):
            with open(canon) as f:
                canon_text = f.read()
        return p.returncode, (p.stderr or "") + (p.stdout or ""), canon_text


def interpreter_errors(output_text):
    """rs274 prints 'executing' and then, on failure, the error and offending line."""
    lines = [l.strip() for l in output_text.splitlines() if l.strip()]
    return [l for l in lines if l != "executing"]
