"""Pure decision, validation, angle-correction, and CSV logging logic for Role D."""

from dataclasses import dataclass, field
import csv
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple

VALID_LABELS = frozenset({'QR', 'ARM', 'CHIP', 'LOGO'})
VALID_VACUUM = frozenset({'HELD', 'EMPTY', 'UNKNOWN'})
VALID_STACK_CHECK = frozenset({'CONSISTENT', 'UNSTABLE', 'UNKNOWN'})
VALID_PHASES = frozenset({'CHECK', 'APPROACH', 'SUCTION', 'TRANSFER', 'PLACE', 'RETREAT'})

DETAIL_CSV_HEADER = [
    '轮次', '尝试编号', '层号', '标签', '格号', '标定版本',
    'x_m', 'y_m', 'edge_rad', 'delta_yaw_rad',
    '选块耗时_s', '接近_s', '吸附_s', '搬运_s', '释放_s', '撤离_s', '验证_s',
    '真空状态', '动作结果', '塔顶', '稳定性', '是否加层', '失败原因',
]


def is_finite_number(val: float) -> bool:
    return isinstance(val, (int, float)) and math.isfinite(val)


def compute_delta_yaw(observed_edge_rad: float, target_edge_rad: float = 0.0) -> float:
    """Compute minimal signed rotation in [-pi/4, +pi/4] (90-degree square symmetry)."""
    if not (is_finite_number(observed_edge_rad) and is_finite_number(target_edge_rad)):
        raise ValueError('edge angles must be finite numbers')
    half_pi = math.pi / 2.0
    quarter_pi = math.pi / 4.0
    return (target_edge_rad - observed_edge_rad + quarter_pi) % half_pi - quarter_pi


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def select_unique_target(
    targets: Sequence,
    expected_label: str,
    min_confidence: float,
) -> Tuple[Optional[object], str]:
    """Return (target, '') if expected_label has a unique valid candidate, else (None, reason)."""
    if not expected_label or expected_label not in VALID_LABELS:
        return None, f'invalid expected_label={expected_label!r}'

    same_label = [t for t in targets if t.label == expected_label]
    if len(same_label) == 0:
        return None, f'target {expected_label} missing in scene'
    if len(same_label) > 1:
        return None, f'duplicate targets for {expected_label} (count={len(same_label)})'

    t = same_label[0]
    if not t.valid:
        reason = t.reason if t.reason else 'UNKNOWN'
        return None, f'target {expected_label} invalid: {reason}'
    if not (
        is_finite_number(t.x_m)
        and is_finite_number(t.y_m)
        and is_finite_number(t.edge_rad)
        and is_finite_number(t.confidence)
    ):
        return None, f'target {expected_label} has non-finite values'
    if t.confidence < min_confidence:
        return None, f'target {expected_label} low confidence ({t.confidence:.2f} < {min_confidence:.2f})'
    return t, ''


def validate_scene_basic(
    scene,
    expected_calibration_id: str,
    now_sec: float,
    max_age_sec: float,
) -> Tuple[bool, str]:
    """Validate TableScene freshness, frame_id, calibration_id, and enum strings."""
    if scene is None:
        return False, 'no scene received'
    if scene.header.frame_id != 'table':
        return False, f'invalid scene frame_id={scene.header.frame_id!r} (expected table)'
    if not scene.calibration_id:
        return False, 'empty scene calibration_id'
    if expected_calibration_id and scene.calibration_id != expected_calibration_id:
        return False, (
            f'calibration_id mismatch: got {scene.calibration_id!r}, '
            f'expected {expected_calibration_id!r}'
        )
    scene_sec = stamp_to_sec(scene.header.stamp)
    age = now_sec - scene_sec
    if age > max_age_sec:
        return False, f'stale scene (age={age:.2f}s > {max_age_sec:.2f}s)'
    if age < -1.0:
        return False, f'future scene timestamp (age={age:.2f}s)'
    if scene.stack_check not in VALID_STACK_CHECK:
        return False, f'invalid stack_check={scene.stack_check!r}'
    if not scene.top_label:
        return False, 'empty top_label'
    return True, ''


def validate_robot_state(
    state,
    now_sec: float,
    max_age_sec: float,
) -> Tuple[bool, str]:
    """Validate RobotState freshness, fault, and vacuum enum."""
    if state is None:
        return False, 'no robot_state received'
    age = now_sec - stamp_to_sec(state.header.stamp)
    if age > max_age_sec:
        return False, f'stale robot_state (age={age:.2f}s > {max_age_sec:.2f}s)'
    if state.vacuum not in VALID_VACUUM:
        return False, f'invalid robot vacuum state={state.vacuum!r}'
    if state.fault:
        return False, f'robot fault: {state.fault}'
    return True, ''


@dataclass
class AttemptRecord:
    round_id: str
    attempt_id: str
    layer: int
    label: str
    cell: int
    calibration_id: str
    x_m: float
    y_m: float
    edge_rad: float
    delta_yaw_rad: float
    select_duration_s: float = 0.0
    dispatch_mono: float = 0.0
    phase_starts: Dict[str, float] = field(default_factory=dict)
    phase_durations: Dict[str, float] = field(default_factory=dict)
    current_phase: str = ''
    verify_start_mono: float = 0.0
    verify_duration_s: float = 0.0
    last_vacuum: str = 'UNKNOWN'
    result_code: str = 'UNKNOWN'
    top_label: str = 'UNKNOWN'
    stack_check: str = 'UNKNOWN'
    committed: bool = False
    fail_reason: str = ''

    def record_phase(self, phase: str, now_mono: float, vacuum: str) -> None:
        if vacuum in VALID_VACUUM:
            self.last_vacuum = vacuum
        if phase == self.current_phase:
            return
        if self.current_phase and self.current_phase in self.phase_starts:
            elapsed = max(0.0, now_mono - self.phase_starts[self.current_phase])
            self.phase_durations[self.current_phase] = (
                self.phase_durations.get(self.current_phase, 0.0) + elapsed
            )
        self.current_phase = phase
        self.phase_starts[phase] = now_mono

    def finish_active_phase(self, now_mono: float) -> None:
        if self.current_phase and self.current_phase in self.phase_starts:
            elapsed = max(0.0, now_mono - self.phase_starts[self.current_phase])
            self.phase_durations[self.current_phase] = (
                self.phase_durations.get(self.current_phase, 0.0) + elapsed
            )
            self.current_phase = ''

    def to_csv_row(self) -> List[str]:
        def fmt_dur(phase_key: str) -> str:
            val = self.phase_durations.get(phase_key)
            return f'{val:.3f}' if val is not None else 'UNKNOWN'

        return [
            self.round_id,
            self.attempt_id,
            str(self.layer),
            self.label,
            str(self.cell),
            self.calibration_id,
            f'{self.x_m:.4f}',
            f'{self.y_m:.4f}',
            f'{self.edge_rad:.4f}',
            f'{self.delta_yaw_rad:.4f}',
            f'{self.select_duration_s:.3f}',
            fmt_dur('APPROACH'),
            fmt_dur('SUCTION'),
            fmt_dur('TRANSFER'),
            fmt_dur('PLACE'),
            fmt_dur('RETREAT'),
            f'{self.verify_duration_s:.3f}',
            self.last_vacuum if self.last_vacuum else 'UNKNOWN',
            self.result_code if self.result_code else 'UNKNOWN',
            self.top_label if self.top_label else 'UNKNOWN',
            self.stack_check if self.stack_check else 'UNKNOWN',
            'YES' if self.committed else 'NO',
            self.fail_reason,
        ]


def append_attempt_csv(log_dir: str, record: AttemptRecord) -> str:
    os.makedirs(log_dir, exist_ok=True)
    csv_path = os.path.join(log_dir, f'{record.round_id}_attempts.csv')
    write_header = not os.path.exists(csv_path)
    with open(csv_path, 'a', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        if write_header:
            writer.writerow(DETAIL_CSV_HEADER)
        writer.writerow(record.to_csv_row())
    return csv_path


def evaluate_post_vision(
    active_attempt_id: str,
    result_attempt_id: str,
    result_code: str,
    terminal_succeeded: bool,
    released: bool,
    clear_of_scene: bool,
    expected_label: str,
    expected_prev_top: str,
    post_scene,
    scene_is_post_clear: bool,
    robot_vacuum: str,
    retry_budget_left: bool,
    min_confidence: float,
    allow_retry_on_unknown_vacuum: bool = False,
) -> Tuple[str, str]:
    """
    Evaluate post-action state in vision mode.
    Returns (decision, reason) where decision is one of:
      'IGNORE' | 'WAIT' | 'COMMIT' | 'REOBSERVE' | 'HOLD'
    """
    if not result_attempt_id or result_attempt_id != active_attempt_id:
        return 'IGNORE', f'attempt_id mismatch: got {result_attempt_id!r}, active {active_attempt_id!r}'

    if not result_code:
        return 'HOLD', 'empty result code (not treated as OK)'

    if not clear_of_scene:
        return 'HOLD', 'robot did not report clear_of_scene=true'

    # Fatal / non-retryable action codes -> immediate HOLD
    if result_code not in ('OK', 'NO_PICK'):
        return 'HOLD', f'non-retryable result code={result_code!r}'

    if result_code == 'OK' and (not terminal_succeeded or not released):
        return 'HOLD', f'OK result invalid: terminal_succeeded={terminal_succeeded}, released={released}'

    # Wait for a fresh unoccluded frame strictly after clear_of_scene confirmation
    if post_scene is None or not scene_is_post_clear:
        return 'WAIT', 'waiting for post-retreat fresh scene'
    if not post_scene.grid_visible:
        return 'WAIT', 'waiting for grid_visible=true (scene occluded)'

    # Branch 1: NO_PICK retry evaluation
    if result_code == 'NO_PICK':
        vac_ok = (robot_vacuum == 'EMPTY') or (
            allow_retry_on_unknown_vacuum and robot_vacuum == 'UNKNOWN'
        )
        if not vac_ok:
            return 'HOLD', f'NO_PICK but robot vacuum is {robot_vacuum!r} (must be EMPTY to retry)'
        if post_scene.top_label != expected_prev_top:
            return 'HOLD', (
                f'NO_PICK but tower top changed: got {post_scene.top_label!r}, '
                f'expected {expected_prev_top!r}'
            )
        target, err = select_unique_target(post_scene.targets, expected_label, min_confidence)
        if target is None:
            return 'HOLD', f'NO_PICK target not uniquely visible in source grid: {err}'
        if not retry_budget_left:
            return 'HOLD', f'NO_PICK retry budget exhausted for {expected_label}'
        return 'REOBSERVE', f'NO_PICK verified safe to retry {expected_label}'

    # Branch 2: OK commit evaluation
    remaining_same = [t for t in post_scene.targets if t.label == expected_label]
    if remaining_same:
        return 'WAIT', f'{expected_label} still detected in source grid after OK'
    if post_scene.top_label != expected_label:
        return 'WAIT', f'tower top is {post_scene.top_label!r}, expected {expected_label!r}'
    if post_scene.stack_check == 'UNSTABLE':
        return 'HOLD', f'stack_check=UNSTABLE after placing {expected_label}'
    if post_scene.stack_check != 'CONSISTENT':
        return 'WAIT', f'waiting for stack_check=CONSISTENT (got {post_scene.stack_check!r})'

    return 'COMMIT', f'verified layer {expected_label} placed and CONSISTENT'
