"""UNIT tests (no LinuxCNC needed): I/O map validation/generation and canon analysis.

The canonical-output fixture below was captured from a real rs274 run of
programs/demo_rect_40x30.ngc (Phase 1); it is static input, not a mock of LinuxCNC.
Run:  python3 -m unittest -v tests/unit/test_iomap_validate.py
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "gateway"))
import iomap  # noqa: E402
import validate  # noqa: E402

BASE = {"num_dio": 8,
        "outputs": {"door_open_req": {"pin": 0}},
        "inputs": {"door_is_open": {"pin": 0}, "door_is_closed": {"pin": 1}},
        "timeouts_s": {"door": 5},
        "initial_inputs": {"door_is_closed": 1}}


def variant(**kw):
    d = {k: (dict(v) if isinstance(v, dict) else v) for k, v in BASE.items()}
    d.update(kw)
    return d


class IoMapTests(unittest.TestCase):
    def test_valid_map_generates_hal_and_ngc(self):
        m = iomap.parse(BASE)
        hal = m.hal_text()
        self.assertIn("net cnc-out-door_open_req motion.digital-out-00", hal)
        self.assertIn("net cnc-in-door_is_closed => motion.digital-in-01", hal)
        self.assertIn("sets cnc-in-door_is_closed 1", hal)
        self.assertIn("sets cnc-in-door_is_open 0", hal)
        ngc = m.ngc_text()
        self.assertIn("#<_io_door_open_req> = 0", ngc)
        self.assertIn("#<_t_door> = 5.0", ngc)
        self.assertTrue(ngc.strip().endswith("M2"))

    def test_shipped_io_map_is_valid(self):
        path = os.path.join(os.path.dirname(__file__), "..", "..", "config", "io_map.yaml")
        m = iomap.load(path)
        self.assertIn("door_is_open", m.inputs)

    def test_rejects_duplicate_pin(self):
        with self.assertRaisesRegex(iomap.IoMapError, "pin 0 used by both"):
            iomap.parse(variant(inputs={"a": {"pin": 0}, "b": {"pin": 0}}))

    def test_rejects_pin_out_of_range(self):
        with self.assertRaisesRegex(iomap.IoMapError, "outside"):
            iomap.parse(variant(outputs={"x": {"pin": 8}}))

    def test_rejects_bad_name_and_bool_pin(self):
        with self.assertRaises(iomap.IoMapError):
            iomap.parse(variant(outputs={"Bad-Name": {"pin": 1}}))
        with self.assertRaises(iomap.IoMapError):
            iomap.parse(variant(outputs={"x": {"pin": True}}))

    def test_rejects_name_used_as_input_and_output(self):
        with self.assertRaisesRegex(iomap.IoMapError, "both input and output"):
            iomap.parse(variant(outputs={"door_is_open": {"pin": 3}}))

    def test_rejects_initial_value_for_unknown_input(self):
        with self.assertRaises(iomap.IoMapError):
            iomap.parse(variant(initial_inputs={"ghost": 1}))

    def test_lookup_unknown_pin(self):
        with self.assertRaises(iomap.IoMapError):
            iomap.parse(BASE).output_pin("nope")


CANON = """\
    1 N..... USE_LENGTH_UNITS(CANON_UNITS_MM)
    2 N..... SET_G5X_OFFSET(1, -20.0000, -15.0000, -160.0000, 0.0000, 0.0000, 0.0000)
    3 N..... SET_G92_OFFSET(0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000)
    4 N..... SET_XY_ROTATION(0.0000)
   20 N..... SELECT_TOOL(1)
   25 N..... USE_TOOL_LENGTH_OFFSET(0.0000 0.0000 50.0000, 0.0000 0.0000 0.0000, 0.0000 0.0000 0.0000)
   29 N..... STRAIGHT_TRAVERSE(-15.0000, -15.0000, 10.0000, 0.0000, 0.0000, 0.0000)
   32 N..... STRAIGHT_FEED(-15.0000, -15.0000, -2.0000, 0.0000, 0.0000, 0.0000)
   37 N..... ARC_FEED(0.0000, 33.0000, 0.0000, 30.0000, -1, -2.0000, 0.0000, 0.0000, 0.0000)
   48 N..... USE_TOOL_LENGTH_OFFSET(0.0000 0.0000 0.0000, 0.0000 0.0000 0.0000, 0.0000 0.0000 0.0000)
   49 N..... STRAIGHT_TRAVERSE(-15.0000, -15.0000, 160.0000, 0.0000, 0.0000, 0.0000)
   50 N..... MESSAGE(" CNC_PROGRAM_END")
"""
LIMITS = {"X": (-150, 150), "Y": (-150, 150), "Z": (-200, 0)}


class CanonAnalysisTests(unittest.TestCase):
    def test_extents_include_offsets_and_tool_length(self):
        a = validate.analyse_canon(CANON, LIMITS, "CNC_PROGRAM_END")
        self.assertEqual(a["joint_extents_mm"]["min"], [-35.0, -30.0, -112.0])
        # arc centre (0,30) r=3 -> conservative max Y = 33 + (-15) = 18
        self.assertEqual(a["joint_extents_mm"]["max"][1], 18.0)
        self.assertEqual(a["joint_extents_mm"]["max"][2], 0.0)
        self.assertEqual(a["tools"], [1])
        self.assertTrue(a["end_marker_reached"])
        self.assertEqual(a["limit_violations"], [])

    def test_limit_violation_detected(self):
        a = validate.analyse_canon(CANON, {"X": (-30, 150), "Y": (-150, 150), "Z": (-200, 0)},
                                   "CNC_PROGRAM_END")
        self.assertTrue(a["limit_violations"])
        self.assertEqual(a["limit_violations"][0]["axis"], "X")

    def test_missing_marker(self):
        a = validate.analyse_canon(CANON.replace("CNC_PROGRAM_END", "X"), LIMITS, "CNC_PROGRAM_END")
        self.assertFalse(a["end_marker_reached"])

    def test_interpreter_error_lines(self):
        self.assertEqual(validate.interpreter_errors("executing\nG-code out of range\nG999 X5\n"),
                         ["G-code out of range", "G999 X5"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
