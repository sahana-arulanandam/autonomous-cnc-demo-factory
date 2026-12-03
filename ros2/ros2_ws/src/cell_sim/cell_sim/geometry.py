"""Material-removal model (pure Python, unit-tested).

The machined boss is derived from the tool-centre path LinuxCNC ACTUALLY executed (sampled
/cnc/joint_states while the true tool tip was below the true stock top) and the TRUE tool radius.
For an outside profile the tool centre runs at distance R_table outside the boss, so

    boss width = (x extent of the side passes) - 2 * R_true

A cutter-radius compensation error therefore shows up as 2 * (R_table - R_true).
This is a geometric model, not a cutting simulation (no deflection, no burrs).
"""


def boss_geometry(samples, r_true_mm, stock_center_mm, stock_top_mm):
    """samples: [(x, y, tip_z)] machine mm. Returns dict or None if nothing was cut."""
    if len(samples) < 8:
        return None
    xs = [s[0] for s in samples]
    ys = [s[1] for s in samples]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    # Middle THIRD of the sampled range. With range/4 the band edge fell exactly on the bottom pass of the
    # job program (lead-in at Y-10), and float noise decided whether that pass counted (J-025).
    hx, hy = (max(xs) - min(xs)) / 6, (max(ys) - min(ys)) / 6
    side_x = [s[0] for s in samples if abs(s[1] - cy) < hy]    # left/right passes (middle band in y)
    side_y = [s[1] for s in samples if abs(s[0] - cx) < hx]    # bottom/top passes (middle band in x)
    if not side_x or not side_y:
        return None
    x0, x1 = min(side_x), max(side_x)
    y0, y1 = min(side_y), max(side_y)
    return {
        'width_x_mm': (x1 - x0) - 2 * r_true_mm,
        'length_y_mm': (y1 - y0) - 2 * r_true_mm,
        'depth_mm': stock_top_mm - min(s[2] for s in samples),
        'center_offset_x_mm': (x0 + x1) / 2 - stock_center_mm[0],
        'center_offset_y_mm': (y0 + y1) / 2 - stock_center_mm[1],
        'samples': len(samples),
    }
