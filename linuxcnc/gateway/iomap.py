"""I/O map: load + validate configs/io_map.yaml and generate HAL / NGC artefacts.

Pure Python (no linuxcnc/hal import) so it is unit-testable anywhere.
CLI:  python3 iomap.py <io_map.yaml> <out_dir>   -> writes io.hal and io_map.ngc
"""
import os
import re
import sys

import yaml

_NAME_RE = re.compile(r"^[a-z][a-z0-9_]{0,30}$")


class IoMapError(ValueError):
    pass


class IoMap:
    def __init__(self, num_dio, outputs, inputs, timeouts_s, initial_inputs, num_aio=4, status_outputs=None,
                 status_analog=None, fault_codes=None):
        self.num_aio = num_aio
        self.status_outputs = status_outputs or {}   # name -> {"pin", "desc"} (digital, run status)
        self.status_analog = status_analog or {}     # name -> {"pin", "desc"} (analog, run status)
        self.fault_codes = fault_codes or {}         # name -> int > 0
        self.num_dio = num_dio
        self.outputs = outputs          # name -> {"pin": int, "desc": str}
        self.inputs = inputs
        self.timeouts_s = timeouts_s    # name -> float
        self.initial_inputs = initial_inputs  # name -> 0/1

    # ---- lookups -------------------------------------------------------
    def output_pin(self, name):
        if name not in self.outputs:
            raise IoMapError(f"unknown output '{name}'")
        return self.outputs[name]["pin"]

    def input_pin(self, name):
        if name not in self.inputs:
            raise IoMapError(f"unknown input '{name}'")
        return self.inputs[name]["pin"]

    def as_dict(self):
        return {"num_dio": self.num_dio, "outputs": self.outputs, "inputs": self.inputs,
                "timeouts_s": self.timeouts_s, "initial_inputs": self.initial_inputs, "num_aio": self.num_aio,
                "status_outputs": self.status_outputs, "status_analog": self.status_analog,
                "fault_codes": self.fault_codes}

    def fault_name(self, code):
        for name, c in self.fault_codes.items():
            if c == int(round(code)):
                return name
        return f"fault_code_{int(round(code))}"

    # ---- generation ----------------------------------------------------
    def hal_text(self):
        lines = ["# GENERATED from io_map.yaml by gateway/iomap.py - do not edit", ""]
        for name, o in sorted(self.outputs.items(), key=lambda kv: kv[1]["pin"]):
            lines.append(f"net cnc-out-{name} motion.digital-out-{o['pin']:02d}")
        lines.append("")
        lines.append("# world-side inputs: signals without a writer, set by the gateway (halcmd sets)")
        for name, i in sorted(self.inputs.items(), key=lambda kv: kv[1]["pin"]):
            lines.append(f"net cnc-in-{name} => motion.digital-in-{i['pin']:02d}")
            lines.append(f"sets cnc-in-{name} {int(self.initial_inputs.get(name, 0))}")
        return "\n".join(lines) + "\n"

    def ngc_text(self):
        lines = ["(GENERATED from io_map.yaml by gateway/iomap.py - do not edit)",
                 "o<io_map> sub"]
        for name, o in sorted(self.outputs.items()):
            lines.append(f"  #<_io_{name}> = {o['pin']}")
        for name, i in sorted(self.inputs.items()):
            lines.append(f"  #<_io_{name}> = {i['pin']}")
        for name, t in sorted(self.timeouts_s.items()):
            lines.append(f"  #<_t_{name}> = {float(t)}")
        for name, o in sorted(self.status_outputs.items()):
            lines.append(f"  #<_io_{name}> = {o['pin']}")
        for name, o in sorted(self.status_analog.items()):
            lines.append(f"  #<_ao_{name}> = {o['pin']}")
        for name, c in sorted(self.fault_codes.items()):
            lines.append(f"  #<_fc_{name}> = {int(c)}")
        lines += ["o<io_map> endsub", "M2"]
        return "\n".join(lines) + "\n"


def _parse_section(raw, section, num_dio):
    entries = raw.get(section) or {}
    if not isinstance(entries, dict):
        raise IoMapError(f"'{section}' must be a mapping")
    out, used = {}, {}
    for name, spec in entries.items():
        if not isinstance(name, str) or not _NAME_RE.match(name):
            raise IoMapError(f"{section}: invalid name {name!r} (lowercase, [a-z0-9_], <=31 chars)")
        if not isinstance(spec, dict) or "pin" not in spec:
            raise IoMapError(f"{section}.{name}: missing 'pin'")
        pin = spec["pin"]
        if not isinstance(pin, int) or isinstance(pin, bool) or not 0 <= pin < num_dio:
            raise IoMapError(f"{section}.{name}: pin {pin!r} outside 0..{num_dio - 1}")
        if pin in used:
            raise IoMapError(f"{section}: pin {pin} used by both '{used[pin]}' and '{name}'")
        used[pin] = name
        out[name] = {"pin": pin, "desc": str(spec.get("desc", ""))}
    return out


def parse(raw):
    if not isinstance(raw, dict):
        raise IoMapError("io map must be a mapping")
    num_dio = raw.get("num_dio")
    if not isinstance(num_dio, int) or not 1 <= num_dio <= 64:
        raise IoMapError("num_dio must be an int in 1..64")
    outputs = _parse_section(raw, "outputs", num_dio)
    inputs = _parse_section(raw, "inputs", num_dio)
    clash = set(outputs) & set(inputs)
    if clash:
        raise IoMapError(f"names used for both input and output: {sorted(clash)}")
    timeouts = {}
    for k, v in (raw.get("timeouts_s") or {}).items():
        if not _NAME_RE.match(str(k)) or not isinstance(v, (int, float)) or not 0 < v <= 600:
            raise IoMapError(f"timeouts_s.{k}: must be a number in (0, 600]")
        timeouts[k] = float(v)
    initial = {}
    for k, v in (raw.get("initial_inputs") or {}).items():
        if k not in inputs:
            raise IoMapError(f"initial_inputs.{k}: not a declared input")
        if v not in (0, 1):
            raise IoMapError(f"initial_inputs.{k}: must be 0 or 1")
        initial[k] = int(v)
    num_aio = raw.get("num_aio", 4)
    if not isinstance(num_aio, int) or not 0 <= num_aio <= 64:
        raise IoMapError("num_aio must be an int in 0..64")
    status_outputs = _parse_section(raw, "status_outputs", num_dio)
    for n, o in status_outputs.items():
        for other in outputs.values():
            if other["pin"] == o["pin"]:
                raise IoMapError(f"status_outputs.{n}: pin {o['pin']} already used by an output")
    status_analog = _parse_section(raw, "status_analog", num_aio) if raw.get("status_analog") else {}
    codes = {}
    for k, v in (raw.get("fault_codes") or {}).items():
        if not _NAME_RE.match(str(k)) or not isinstance(v, int) or isinstance(v, bool) or v <= 0:
            raise IoMapError(f"fault_codes.{k}: must be a positive int")
        if v in codes.values():
            raise IoMapError(f"fault_codes: duplicate code {v}")
        codes[k] = v
    return IoMap(num_dio, outputs, inputs, timeouts, initial, num_aio, status_outputs, status_analog, codes)


def load(path):
    with open(path) as f:
        return parse(yaml.safe_load(f))


def main(argv):
    if len(argv) != 3:
        print("usage: iomap.py <io_map.yaml> <out_dir>", file=sys.stderr)
        return 2
    try:
        m = load(argv[1])
    except (OSError, IoMapError, yaml.YAMLError) as e:
        print(f"io map error: {e}", file=sys.stderr)
        return 1
    os.makedirs(argv[2], exist_ok=True)
    with open(os.path.join(argv[2], "io.hal"), "w") as f:
        f.write(m.hal_text())
    with open(os.path.join(argv[2], "io_map.ngc"), "w") as f:
        f.write(m.ngc_text())
    print(f"generated io.hal and io_map.ngc in {argv[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
