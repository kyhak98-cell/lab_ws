import math

import numpy as np

from lab_pkg.scan_sanitizer_math import long_inf_runs, sanitize


def test_long_inf_runs_only_marks_long_runs():
    r = [1.0] + [math.inf] * 3 + [1.0] + [math.inf] * 40 + [2.0]
    m = long_inf_runs(r, 30)
    assert not m[1:4].any() and m[5:45].all() and not m[0] and not m[-1]


def test_missing_sector_becomes_nan_not_inf():
    r = np.full(100, 3.0)
    r[20:60] = math.inf
    clean, _, st = sanitize(r, -math.pi, 2 * math.pi / 100, 0.3, 20.0, (0., 0., 0.), None)
    assert np.isnan(clean[20:60]).all() and st['missing'] == 40


def test_one_off_return_removed_and_repeated_return_kept():
    n = 360
    inc = 2 * math.pi / n
    base = np.full(n, 4.0)
    _, prev, _ = sanitize(base, -math.pi, inc, 0.3, 20.0, (0., 0., 0.), None)
    ghost = base.copy()
    ghost[10] = 1.13
    clean, _, st = sanitize(ghost, -math.pi, inc, 0.3, 20.0, (0., 0., 0.), prev)
    assert math.isnan(clean[10]) and st['unconfirmed'] == 1
    assert np.allclose(clean[11:], 4.0)


def test_robot_motion_is_compensated():
    n = 360
    inc = 2 * math.pi / n
    r0 = np.full(n, 4.0)
    _, prev, _ = sanitize(r0, -math.pi, inc, 0.3, 20.0, (0., 0., 0.), None)
    clean, _, st = sanitize(r0, -math.pi, inc, 0.3, 20.0, (0., 0., math.radians(10)), prev)
    assert st['unconfirmed'] == 0 and np.isfinite(clean).all()
