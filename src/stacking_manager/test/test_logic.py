"""Unit tests for Role D pure decision & angle-correction logic."""

from types import SimpleNamespace
import math

from stacking_manager.logic import (
    compute_delta_yaw,
    evaluate_post_vision,
    select_unique_target,
)


def _target(label, x=0.1, y=0.1, edge=0.0, conf=0.9, valid=True, reason=''):
    return SimpleNamespace(
        label=label, confidence=conf, cell=1,
        x_m=x, y_m=y, edge_rad=edge, valid=valid, reason=reason,
    )


def _scene(targets, top_label='EMPTY', stack_check='CONSISTENT', grid_visible=True):
    return SimpleNamespace(
        targets=targets, top_label=top_label,
        stack_check=stack_check, grid_visible=grid_visible,
    )


def test_compute_delta_yaw_manual_examples():
    # Manual Section 09: +30 -> -30, -12 -> +12, +80 -> +10, -5 -> +5
    cases = [(30.0, -30.0), (-12.0, 12.0), (80.0, 10.0), (-5.0, 5.0)]
    for obs_deg, exp_deg in cases:
        got = math.degrees(compute_delta_yaw(math.radians(obs_deg), 0.0))
        assert math.isclose(got, exp_deg, abs_tol=1e-9)


def test_select_unique_target_rejects_duplicate_and_invalid():
    t1 = _target('QR')
    t2 = _target('QR')
    tgt, err = select_unique_target([t1, t2], 'QR', 0.5)
    assert tgt is None and 'duplicate' in err

    t_bad = _target('QR', valid=False, reason='out_of_bounds')
    tgt, err = select_unique_target([t_bad], 'QR', 0.5)
    assert tgt is None and 'out_of_bounds' in err


def test_evaluate_post_vision_branches():
    post_ok = _scene([_target('ARM'), _target('CHIP'), _target('LOGO')], top_label='QR')
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-01', result_attempt_id='R01-01',
        result_code='OK', terminal_succeeded=True, released=True, clear_of_scene=True,
        expected_label='QR', expected_prev_top='EMPTY',
        post_scene=post_ok, scene_is_post_clear=True,
        robot_vacuum='EMPTY', retry_budget_left=True, min_confidence=0.5,
    )
    assert dec == 'COMMIT'

    # Old attempt_id ignored
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-02', result_attempt_id='R01-01',
        result_code='OK', terminal_succeeded=True, released=True, clear_of_scene=True,
        expected_label='ARM', expected_prev_top='QR',
        post_scene=post_ok, scene_is_post_clear=True,
        robot_vacuum='EMPTY', retry_budget_left=True, min_confidence=0.5,
    )
    assert dec == 'IGNORE'

    # Empty result code is NEVER treated as OK
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-01', result_attempt_id='R01-01',
        result_code='', terminal_succeeded=True, released=True, clear_of_scene=True,
        expected_label='QR', expected_prev_top='EMPTY',
        post_scene=post_ok, scene_is_post_clear=True,
        robot_vacuum='EMPTY', retry_budget_left=True, min_confidence=0.5,
    )
    assert dec == 'HOLD'

    # NO_PICK with EMPTY vacuum and unchanged scene -> REOBSERVE
    post_nopick = _scene([_target('ARM'), _target('CHIP'), _target('LOGO')], top_label='QR')
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-02', result_attempt_id='R01-02',
        result_code='NO_PICK', terminal_succeeded=False, released=False, clear_of_scene=True,
        expected_label='ARM', expected_prev_top='QR',
        post_scene=post_nopick, scene_is_post_clear=True,
        robot_vacuum='EMPTY', retry_budget_left=True, min_confidence=0.5,
    )
    assert dec == 'REOBSERVE'

    # NO_PICK with UNKNOWN vacuum -> HOLD by default
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-02', result_attempt_id='R01-02',
        result_code='NO_PICK', terminal_succeeded=False, released=False, clear_of_scene=True,
        expected_label='ARM', expected_prev_top='QR',
        post_scene=post_nopick, scene_is_post_clear=True,
        robot_vacuum='UNKNOWN', retry_budget_left=True, min_confidence=0.5,
    )
    assert dec == 'HOLD'

    # NO_PICK with UNKNOWN vacuum -> REOBSERVE only when explicitly enabled
    dec, _ = evaluate_post_vision(
        active_attempt_id='R01-02', result_attempt_id='R01-02',
        result_code='NO_PICK', terminal_succeeded=False, released=False, clear_of_scene=True,
        expected_label='ARM', expected_prev_top='QR',
        post_scene=post_nopick, scene_is_post_clear=True,
        robot_vacuum='UNKNOWN', retry_budget_left=True, min_confidence=0.5,
        allow_retry_on_unknown_vacuum=True,
    )
    assert dec == 'REOBSERVE'
