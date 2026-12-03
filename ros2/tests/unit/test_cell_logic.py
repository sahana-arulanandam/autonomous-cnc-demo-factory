"""UNIT tier: pure cell logic (no ROS graph, no LinuxCNC, no mocks needed)."""
import pytest

from cell_sim.geometry import boss_geometry
from inspection_system.feedback_controller import decide

CFG = {'nominal_radius_mm': 3.0, 'deadband_mm': 0.02, 'max_step_mm': 0.03, 'max_cumulative_mm': 0.15,
       'large_deviation_mm': 0.25, 'consistency_mm': 0.03, 'max_consecutive_rejects': 2, 'max_consecutive_invalid': 2}


def profile_samples(r_table, step=0.5, cx=5.0, cy=5.0, w=40.0, h=30.0, tip=-162.0):
    """Tool-centre path of the job program: boss [cx, cx+w] x [cy, cy+h], centre offset outward by r_table."""
    x0, x1, y0, y1 = cx - r_table, cx + w + r_table, cy - r_table, cy + h + r_table
    pts = []
    n = int((y1 - y0) / step)
    pts += [(x0, y0 + i * step, tip) for i in range(n + 1)]
    pts += [(x0 + i * step, y1, tip) for i in range(int((x1 - x0) / step) + 1)]
    pts += [(x1, y1 - i * step, tip) for i in range(n + 1)]
    pts += [(x1 - i * step, y0, tip) for i in range(int((x1 - x0) / step) + 1)]
    pts += [(-10 + i, -10 + i, tip) for i in range(8)]          # lead-in/out outside the bands
    return pts


def test_boss_width_reflects_radius_error():
    g = boss_geometry(profile_samples(3.0), 2.96, (25.0, 20.0), -160.0)
    assert g['width_x_mm'] == pytest.approx(40.08) and g['length_y_mm'] == pytest.approx(30.08)
    assert g['depth_mm'] == pytest.approx(2.0)
    assert g['center_offset_x_mm'] == pytest.approx(0.0) and g['center_offset_y_mm'] == pytest.approx(0.0)


def test_boss_none_when_not_cut():
    assert boss_geometry([], 3.0, (25, 20), -160) is None


def report(dw, dl, valid=True, tol=0.05, others=0.0):
    feats = [{'feature': 'width_x_mm', 'deviation': dw, 'pass': abs(dw) <= tol},
             {'feature': 'length_y_mm', 'deviation': dl, 'pass': abs(dl) <= tol},
             {'feature': 'depth_mm', 'deviation': others, 'pass': True}]
    return {'valid': valid, 'invalid_reason': '' if valid else 'x', 'features': feats,
            'passed': valid and all(f['pass'] for f in feats)}


def test_pass_inside_deadband_no_correction():
    d, st = decide(report(0.01, 0.012), 3.0, {}, CFG)
    assert d['decision'] == 'ACCEPT' and d['correction_mm'] == 0.0 and st['consecutive_rejects'] == 0


def test_out_of_tolerance_rejected_with_bounded_correction():
    d, st = decide(report(0.08, 0.08), 3.0, {}, CFG)
    assert d['decision'] == 'REJECT' and d['correction_mm'] == pytest.approx(-0.03)   # -0.04 clamped
    assert st['consecutive_rejects'] == 1


def test_inconsistent_deviation_is_not_blamed_on_radius():
    d, _ = decide(report(0.08, -0.02), 3.0, {}, CFG)
    assert d['decision'] == 'REJECT' and d['correction_mm'] == 0.0


def test_large_deviation_safe_stop_no_correction():
    d, _ = decide(report(0.5, 0.5), 3.0, {}, CFG)
    assert d['decision'] == 'SAFE_STOP' and d['escalate'] and d['correction_mm'] == 0.0


def test_repeated_rejects_escalate():
    d, st = decide(report(0.08, 0.08), 3.0, {'consecutive_rejects': 1}, CFG)
    assert d['decision'] == 'SAFE_STOP' and d['escalate']


def test_invalid_report_never_corrects_and_escalates_when_repeated():
    d, st = decide(report(0.08, 0.08, valid=False), 3.0, {}, CFG)
    assert d['decision'] == 'REJECT' and d['correction_mm'] == 0.0
    d, st = decide(report(0.08, 0.08, valid=False), 3.0, st, CFG)
    assert d['decision'] == 'SAFE_STOP'


def test_cumulative_limit_blocks_correction():
    d, _ = decide(report(0.08, 0.08), 2.86, {}, CFG)           # 2.86 - 0.03 = 2.83: 0.17 from nominal
    assert d['correction_mm'] == 0.0 and d['escalate']


@pytest.mark.parametrize('jitter', [-1e-9, 0.0, 1e-9])
def test_band_selection_is_not_a_knife_edge(jitter):
    """Regression J-025: with the job program's lead-in at Y-10 the old band edge (range/4) fell exactly on
    the bottom pass (y = 5 - R = 2.0); float noise decided whether that whole pass counted as a side pass."""
    r = 3.0
    pts = profile_samples(r, cx=5.0, cy=5.0 + jitter, w=40.0, h=30.0)
    pts = [p for p in pts if p[0] >= -9] + [(-10 + 0.5 * i, -10 + 0.5 * i, -162.0) for i in range(25)]   # job lead-in
    pts += [(2.0 - 0.25 * i, 2.0 + jitter, -162.0) for i in range(9)]   # 'G1 X0': bottom pass overshoots to X0
    g = boss_geometry(pts, r, (25.0, 20.0 + jitter), -160.0)
    assert g['width_x_mm'] == pytest.approx(40.0, abs=1e-6) and g['length_y_mm'] == pytest.approx(30.0, abs=1e-6)
    assert g['center_offset_x_mm'] == pytest.approx(0.0, abs=1e-6)
