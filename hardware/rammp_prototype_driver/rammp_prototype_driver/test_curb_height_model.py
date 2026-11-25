"""Unit tests for rammp_prototype_driver.curb_height_model.

Run from hardware/rammp_prototype_driver:
    python3 -m pytest test/test_curb_height_model.py
"""

import math

from rammp_prototype_driver import curb_height_model as m


def test_measured_poses_within_calibration_tolerance():
    sq_ab = sq_hc = 0.0
    for ai, atf, atd, atr, xtd, hc_meas, ab_meas in m.TEST_POSES:
        e = m.estimate(ai, atf, atd, atr, xtd)
        assert abs(e.closure_residual) < 1e-9
        assert 150.0 < e.ab_branch2 < 180.0
        sq_ab += (e.ab_estimate - ab_meas) ** 2
        sq_hc += (e.hc_estimate - hc_meas) ** 2
    n = len(m.TEST_POSES)
    assert math.sqrt(sq_ab / n) < 0.30
    assert math.sqrt(sq_hc / n) < 0.35


def test_left_right_uses_the_side_specific_signals():
    s = m.estimate_left_right(
        fc_pos=90,
        rc_pos=210,
        ml_pos=250,
        mr_pos=210,
        ml_carriage_pos=0,
        mr_carriage_pos=0,
    )
    left = m.estimate(None, 90, 250, 210, 0)
    right = m.estimate(None, 90, 210, 210, 0)
    assert math.isclose(s.left.hc_estimate, left.hc_estimate)
    assert math.isclose(s.right.hc_estimate, right.hc_estimate)
    assert math.isclose(s.hc_spread, abs(left.hc_estimate - right.hc_estimate))


def test_telemetry_line_uses_serial_field_indices():
    fields = ["0"] * 83
    fields[0] = "TELEMETRY"
    fields[m.TelemetryIndex.RC_POS] = "210"
    fields[m.TelemetryIndex.FC_POS] = "90"
    fields[m.TelemetryIndex.ML_POS] = "250"
    fields[m.TelemetryIndex.MR_POS] = "210"
    t = m.estimate_from_telemetry(",".join(fields))
    s = m.estimate_left_right(90, 210, 250, 210, 0, 0)
    assert math.isclose(t.left.hc_estimate, s.left.hc_estimate)
    assert math.isclose(t.right.hc_estimate, s.right.hc_estimate)


def test_non_telemetry_lines_are_rejected():
    for line in ("SEQ_STATUS,0,5,1", "TELEMETRY,1,2,3"):
        try:
            m.estimate_from_telemetry(line)
        except ValueError:
            continue
        raise AssertionError(f"accepted {line!r}")


def test_guards_only_on_axes_with_a_load_cell():
    assert m.GUARDABLE_KEYFRAME_INDICES == (0, 1, 2, 3)
    assert m.PROBE_GUARD_CONDITION == m.GuardCondition.LESS_THAN


def test_unit_conversion_round_trip():
    assert math.isclose(m.m_to_inch(m.inch_to_m(6.0)), 6.0)


def test_inverse_recovers_measured_poses_with_each_hold():
    k = m.KeyframeIndex
    for _, atf, atd, atr, xtd, _, _ in m.TEST_POSES:
        e = m.estimate(None, atf, atd, atr, xtd)
        for hold in ({"fc_tick": atf}, {"rc_tick": atr}, {"drive_tick": atd}):
            s = m.inverse_kinematics(
                e.hc_estimate, e.ab_estimate, carriage_tick=xtd, **hold
            )
            assert math.isclose(s.ticks[k.FC], atf, abs_tol=1e-6)
            assert math.isclose(s.ticks[k.ML], atd, abs_tol=1e-6)
            assert math.isclose(s.ticks[k.RC], atr, abs_tol=1e-6)


def test_wheel_ticks_for_curb_matches_forward_model():
    k = m.KeyframeIndex
    # (curb height, body angle) pairs inside the reach of FC = 20; nose down
    # lowers the reach (about 5.9 in at -2 deg, 7.1 in level)
    for hc, ab in ((3.0, -2.0), (5.0, -2.0), (3.0, 0.0), (7.0, 0.0), (7.0, 2.0)):
        s = m.wheel_ticks_for_curb(hc, ab, fc_tick=20)
        assert s.held == "FC" and s.ticks[k.FC] == 20.0
        e = m.estimate(
            None,
            s.ticks[k.FC],
            s.ticks[k.ML],
            s.ticks[k.RC],
            s.ticks[k.ML_CARRIAGE],
        )
        assert math.isclose(e.ab_estimate, ab, abs_tol=1e-6)
        assert math.isclose(e.hc_estimate, hc, abs_tol=1e-6)


def test_fc_zero_is_flagged_below_the_firmware_limit():
    s = m.wheel_ticks_for_curb(5.0, 0.0)
    assert s.ticks[m.KeyframeIndex.FC] == 0.0
    assert not s.within_limits
    assert any("lower limit 20" in w for w in s.warnings)


def test_carriage_matters_only_when_tilted():
    k = m.KeyframeIndex
    level = [m.wheel_ticks_for_curb(5.0, 0.0, 20, c).ticks for c in (100, 6000)]
    tilted = [m.wheel_ticks_for_curb(5.0, 3.0, 20, c).ticks for c in (100, 6000)]
    assert math.isclose(level[0][k.ML], level[1][k.ML], abs_tol=1e-9)
    assert abs(tilted[0][k.ML] - tilted[1][k.ML]) > 5.0
    assert math.isclose(tilted[0][k.RC], tilted[1][k.RC], abs_tol=1e-9)


def test_drive_height_sets_the_drive_wheel_bottom():
    s = m.wheel_ticks_for_curb(4.0, 0.0, fc_tick=20, drive_height=4.0)
    assert abs(s.front_residual) < 1e-9 and abs(s.drive_residual) < 1e-9
    assert math.isclose(m.closure_residual(0.0, s.joints), 4.0, abs_tol=1e-9)


def test_scan_without_a_hold_stays_inside_the_ranges():
    s = m.inverse_kinematics(5.0, 0.0)
    assert s.held == "scan"
    assert s.within_limits and s.within_calibration and not s.warnings


def test_keyframe_targets_follow_keyframe_order():
    s = m.wheel_ticks_for_curb(5.0, 0.0, fc_tick=20)
    targets = s.keyframe_targets(include_carriage=False)
    assert len(targets) == 10
    assert targets[m.KeyframeIndex.FC] == 20.0
    assert targets[m.KeyframeIndex.ML_CARRIAGE] is None
    assert targets[m.KeyframeIndex.DRIVE_FB] is None


def test_inverse_errors():
    cases = (
        {"fc_tick": 0.0, "rc_tick": 300.0},  # two holds over-determine
        {"fc_tick": 0.0, "hc": 30.0},  # out of reach
    )
    for kwargs in cases:
        args = {"hc": 5.0, "ab": 0.0}
        args.update(kwargs)
        try:
            m.inverse_kinematics(**args)
        except ValueError:
            continue
        raise AssertionError(f"accepted {kwargs}")
