"""Role D ROS 2 Task Scheduler Node (stacking_manager).

Implements the 7-state machine specified in MiniCobo开发手册 Section 06:
  INIT -> OBSERVE -> SELECT -> DISPATCH -> EXECUTING -> VERIFY -> DONE / HOLD

Supports:
  - mode='vision': subscribes to /blocks/scene (B) + /robot/state (C), calls /robot/pick_place (C)
  - mode='fixed' : uses fixed_picks_* coordinates for Stage 2 (M1/M2 with C) without requiring A/B
"""

from enum import Enum
import json
import math
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as RosTime
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from stacking_interfaces.action import PickPlace
from stacking_interfaces.msg import RobotState, TableScene

from stacking_manager.logic import (
    AttemptRecord,
    VALID_LABELS,
    append_attempt_csv,
    compute_delta_yaw,
    evaluate_post_vision,
    is_finite_number,
    select_unique_target,
    stamp_to_sec,
    validate_robot_state,
    validate_scene_basic,
)


class State(Enum):
    INIT = 'INIT'
    OBSERVE = 'OBSERVE'
    SELECT = 'SELECT'
    DISPATCH = 'DISPATCH'
    EXECUTING = 'EXECUTING'
    VERIFY = 'VERIFY'
    DONE = 'DONE'
    HOLD = 'HOLD'


class StackingManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('stacking_manager')

        # Declare parameters
        self.declare_parameter('mode', 'vision')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('round_id', 'R01')
        self.declare_parameter('calibration_id', 'cal_v1')
        self.declare_parameter('order', ['QR', 'ARM', 'CHIP', 'LOGO'])
        self.declare_parameter('place_x_m', 0.220)
        self.declare_parameter('place_y_m', 0.075)
        self.declare_parameter('target_edge_rad', 0.0)
        self.declare_parameter('fixed_picks_x_m', [0.075, 0.025, 0.075, 0.075])
        self.declare_parameter('fixed_picks_y_m', [0.125, 0.075, 0.075, 0.025])
        self.declare_parameter('fixed_picks_edge_rad', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('max_retries_per_layer', 1)
        self.declare_parameter('allow_retry_on_unknown_vacuum', False)
        self.declare_parameter('min_confidence', 0.50)
        self.declare_parameter('scene_max_age_sec', 2.0)
        self.declare_parameter('robot_state_max_age_sec', 2.0)
        self.declare_parameter('execute_timeout_sec', 60.0)
        self.declare_parameter('verify_timeout_sec', 10.0)
        self.declare_parameter('time_limit_sec', 180.0)
        self.declare_parameter('min_cycle_margin_sec', 15.0)
        self.declare_parameter('log_dir', '/root/ros2_ws/stacking_logs')

        self._load_config()

        # Runtime state
        self.state = State.INIT
        self.hold_reason = ''
        self.confirmed_layers = 0
        self.attempt_seq = 0
        self.retries_for_current_layer = 0
        self.round_start_mono: Optional[float] = None
        self.round_end_mono: Optional[float] = None

        self.latest_scene: Optional[TableScene] = None
        self.latest_robot_state: Optional[RobotState] = None

        # Selected candidate for DISPATCH
        self.selected_goal_info: Optional[dict] = None
        self.observe_start_mono: float = 0.0

        # Active in-flight action tracking
        self.in_flight = False
        self.active_attempt_id = ''
        self.active_record: Optional[AttemptRecord] = None
        self.active_goal_handle = None
        self.action_dispatch_mono = 0.0

        # Action completion waiting for VERIFY
        self.pending_result_status: Optional[int] = None
        self.pending_result = None
        self.clear_received_ros_sec: float = 0.0
        self.verify_start_mono: float = 0.0

        # QoS: reliable, keep last 1 for scene & state
        reliable_latest = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.scene_sub = self.create_subscription(
            TableScene, '/blocks/scene', self._on_scene, reliable_latest
        )
        self.robot_state_sub = self.create_subscription(
            RobotState, '/robot/state', self._on_robot_state, reliable_latest
        )
        self.status_pub = self.create_publisher(String, '/stacking_manager/status', 10)
        self.pick_place_client = ActionClient(self, PickPlace, '/robot/pick_place')

        # Control services
        self.srv_start = self.create_service(Trigger, '/stacking_manager/start', self._srv_start)
        self.srv_resume = self.create_service(Trigger, '/stacking_manager/resume', self._srv_resume)
        self.srv_cancel = self.create_service(Trigger, '/stacking_manager/cancel', self._srv_cancel)
        self.srv_reset = self.create_service(Trigger, '/stacking_manager/reset', self._srv_reset)

        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f'stacking_manager initialized: mode={self.mode}, order={self.order}, '
            f'cal={self.calibration_id}, auto_start={self.auto_start}. '
            f'Waiting in INIT (call /stacking_manager/start).'
        )

    def _load_config(self) -> None:
        self.mode = str(self.get_parameter('mode').value).strip().lower()
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.round_id = str(self.get_parameter('round_id').value).strip()
        self.calibration_id = str(self.get_parameter('calibration_id').value).strip()
        self.order = [str(x).strip() for x in self.get_parameter('order').value]
        self.place_x_m = float(self.get_parameter('place_x_m').value)
        self.place_y_m = float(self.get_parameter('place_y_m').value)
        self.target_edge_rad = float(self.get_parameter('target_edge_rad').value)
        self.fixed_picks_x_m = [float(x) for x in self.get_parameter('fixed_picks_x_m').value]
        self.fixed_picks_y_m = [float(x) for x in self.get_parameter('fixed_picks_y_m').value]
        self.fixed_picks_edge_rad = [
            float(x) for x in self.get_parameter('fixed_picks_edge_rad').value
        ]
        self.max_retries_per_layer = int(self.get_parameter('max_retries_per_layer').value)
        self.allow_retry_on_unknown_vacuum = bool(
            self.get_parameter('allow_retry_on_unknown_vacuum').value
        )
        self.min_confidence = float(self.get_parameter('min_confidence').value)
        self.scene_max_age_sec = float(self.get_parameter('scene_max_age_sec').value)
        self.robot_state_max_age_sec = float(self.get_parameter('robot_state_max_age_sec').value)
        self.execute_timeout_sec = float(self.get_parameter('execute_timeout_sec').value)
        self.verify_timeout_sec = float(self.get_parameter('verify_timeout_sec').value)
        self.time_limit_sec = float(self.get_parameter('time_limit_sec').value)
        self.min_cycle_margin_sec = float(self.get_parameter('min_cycle_margin_sec').value)
        self.log_dir = str(self.get_parameter('log_dir').value)

        if self.mode not in ('vision', 'fixed'):
            raise ValueError(f'Unsupported mode: {self.mode!r}')
        if not self.order or any(lbl not in VALID_LABELS for lbl in self.order):
            raise ValueError(f'Invalid order parameter: {self.order!r}')
        if not (is_finite_number(self.place_x_m) and is_finite_number(self.place_y_m)):
            raise ValueError('place_x_m and place_y_m must be finite')

    def _now_ros_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _elapsed_round_sec(self) -> float:
        if self.round_start_mono is None:
            return 0.0
        end = self.round_end_mono if self.round_end_mono is not None else time.monotonic()
        return max(0.0, end - self.round_start_mono)

    def _remaining_time_sec(self) -> float:
        return max(0.0, self.time_limit_sec - self._elapsed_round_sec())

    def _set_state(self, new_state: State, reason: str = '') -> None:
        if self.state != new_state:
            self.get_logger().info(
                f'[STATE] {self.state.value} -> {new_state.value}'
                + (f' ({reason})' if reason else '')
            )
        self.state = new_state
        if new_state == State.HOLD:
            self.hold_reason = reason
            self.round_end_mono = time.monotonic()
        elif new_state == State.DONE:
            self.hold_reason = ''
            self.round_end_mono = time.monotonic()
        elif new_state == State.OBSERVE:
            self.hold_reason = ''
            self.observe_start_mono = time.monotonic()

    def _enter_hold(self, reason: str, finalize_record: bool = False) -> None:
        self.get_logger().error(f'[HOLD] {reason}')
        if finalize_record and self.active_record is not None:
            now_mono = time.monotonic()
            self.active_record.finish_active_phase(now_mono)
            if self.verify_start_mono > 0.0:
                self.active_record.verify_duration_s = max(0.0, now_mono - self.verify_start_mono)
            self.active_record.committed = False
            self.active_record.fail_reason = reason
            append_attempt_csv(self.log_dir, self.active_record)
            self.active_record = None
        self.in_flight = False
        self.active_attempt_id = ''
        self.active_goal_handle = None
        self.pending_result = None
        self.pending_result_status = None
        self._set_state(State.HOLD, reason)

    def _on_scene(self, msg: TableScene) -> None:
        # Only keep newer or equal timestamped frames
        if self.latest_scene is not None:
            if stamp_to_sec(msg.header.stamp) < stamp_to_sec(self.latest_scene.header.stamp):
                return
        self.latest_scene = msg

    def _on_robot_state(self, msg: RobotState) -> None:
        self.latest_robot_state = msg
        if self.active_record is not None and msg.vacuum in ('HELD', 'EMPTY', 'UNKNOWN'):
            self.active_record.last_vacuum = msg.vacuum

    def _check_ready_to_start(self) -> tuple:
        now_sec = self._now_ros_sec()
        if not self.pick_place_client.server_is_ready():
            return False, 'PickPlace action server /robot/pick_place not ready'
        ok_robot, err_robot = validate_robot_state(
            self.latest_robot_state, now_sec, self.robot_state_max_age_sec
        )
        if not ok_robot:
            return False, f'robot state check failed: {err_robot}'
        if not self.latest_robot_state.ready or self.latest_robot_state.busy:
            return False, (
                f'robot not idle/ready (ready={self.latest_robot_state.ready}, '
                f'busy={self.latest_robot_state.busy})'
            )

        if self.mode == 'vision':
            ok_scene, err_scene = validate_scene_basic(
                self.latest_scene, self.calibration_id, now_sec, self.scene_max_age_sec
            )
            if not ok_scene:
                return False, f'initial scene check failed: {err_scene}'
            if not self.latest_scene.grid_visible:
                return False, 'initial scene occluded (grid_visible=false)'
            if self.confirmed_layers == 0 and self.latest_scene.top_label != 'EMPTY':
                return False, (
                    f'collection zone not empty at start (top_label={self.latest_scene.top_label!r})'
                )
            # Verify all remaining expected classes are present initially
            for lbl in self.order[self.confirmed_layers:]:
                tgt, err = select_unique_target(self.latest_scene.targets, lbl, self.min_confidence)
                if tgt is None:
                    return False, f'initial target check failed: {err}'
        else:
            n = len(self.order)
            if (
                len(self.fixed_picks_x_m) < n
                or len(self.fixed_picks_y_m) < n
                or len(self.fixed_picks_edge_rad) < n
            ):
                return False, 'fixed_picks_* arrays shorter than order length'
        return True, 'ready'

    def _srv_start(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        if self.state != State.INIT:
            resp.success = False
            resp.message = f'Cannot start from state {self.state.value} (must be INIT)'
            return resp
        ok, msg = self._check_ready_to_start()
        if not ok:
            resp.success = False
            resp.message = msg
            return resp
        self.round_start_mono = time.monotonic()
        self.round_end_mono = None
        self._set_state(State.OBSERVE, 'manual start')
        resp.success = True
        resp.message = f'Started round {self.round_id} in {self.mode} mode'
        return resp

    def _srv_resume(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        if self.state != State.HOLD:
            resp.success = False
            resp.message = f'Cannot resume from state {self.state.value} (must be HOLD)'
            return resp
        if self.in_flight:
            resp.success = False
            resp.message = 'Action still in flight; cannot resume yet'
            return resp
        ok_robot, err_robot = validate_robot_state(
            self.latest_robot_state, self._now_ros_sec(), self.robot_state_max_age_sec
        )
        if not ok_robot or not self.latest_robot_state.ready or self.latest_robot_state.busy:
            resp.success = False
            resp.message = f'Robot not ready to resume: {err_robot}'
            return resp
        self.round_end_mono = None
        self.retries_for_current_layer = 0
        self._set_state(State.OBSERVE, 'manual resume from HOLD')
        resp.success = True
        resp.message = f'Resumed from layer {self.confirmed_layers}'
        return resp

    def _srv_cancel(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        if self.active_goal_handle is not None and self.state == State.EXECUTING:
            self.active_goal_handle.cancel_goal_async()
            self.get_logger().warn(f'Requested cancel for active goal {self.active_attempt_id}')
            resp.success = True
            resp.message = f'Cancel requested for {self.active_attempt_id}'
            return resp
        self._enter_hold('manual cancel requested', finalize_record=False)
        resp.success = True
        resp.message = 'Transitioned to HOLD'
        return resp

    def _srv_reset(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        if self.in_flight:
            resp.success = False
            resp.message = 'Cannot reset while an action is in flight'
            return resp
        self.confirmed_layers = 0
        self.attempt_seq = 0
        self.retries_for_current_layer = 0
        self.round_start_mono = None
        self.round_end_mono = None
        self.selected_goal_info = None
        self.active_record = None
        self.pending_result = None
        self.pending_result_status = None
        self._set_state(State.INIT, 'manual reset')
        resp.success = True
        resp.message = 'Reset to INIT'
        return resp

    def _publish_status(self) -> None:
        payload = {
            'state': self.state.value,
            'mode': self.mode,
            'round_id': self.round_id,
            'confirmed_layers': self.confirmed_layers,
            'total_layers': len(self.order),
            'next_label': (
                self.order[self.confirmed_layers]
                if self.confirmed_layers < len(self.order)
                else ''
            ),
            'active_attempt_id': self.active_attempt_id,
            'elapsed_sec': round(self._elapsed_round_sec(), 2),
            'remaining_sec': round(self._remaining_time_sec(), 2),
            'hold_reason': self.hold_reason,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)

    def _tick(self) -> None:
        self._publish_status()

        if self.state == State.INIT:
            if self.auto_start:
                ok, _ = self._check_ready_to_start()
                if ok:
                    self.round_start_mono = time.monotonic()
                    self.round_end_mono = None
                    self._set_state(State.OBSERVE, 'auto_start')
            return

        if self.state in (State.DONE, State.HOLD):
            return

        # Monitor robot fault continuously
        if self.latest_robot_state is not None and self.latest_robot_state.fault:
            self._enter_hold(
                f'robot fault reported: {self.latest_robot_state.fault}',
                finalize_record=(self.active_record is not None),
            )
            return

        if self.state == State.OBSERVE:
            self._step_observe()
        elif self.state == State.SELECT:
            self._step_select()
        elif self.state == State.DISPATCH:
            self._step_dispatch()
        elif self.state == State.EXECUTING:
            self._step_executing()
        elif self.state == State.VERIFY:
            self._step_verify()

    def _step_observe(self) -> None:
        if self.confirmed_layers >= len(self.order):
            self._set_state(State.DONE, 'all layers confirmed')
            return

        # Check time budget before starting a new layer
        remaining = self._remaining_time_sec()
        if remaining < self.min_cycle_margin_sec:
            self._enter_hold(
                f'insufficient remaining time ({remaining:.1f}s < {self.min_cycle_margin_sec:.1f}s)'
            )
            return

        now_sec = self._now_ros_sec()
        ok_robot, err_robot = validate_robot_state(
            self.latest_robot_state, now_sec, self.robot_state_max_age_sec
        )
        if not ok_robot:
            self._enter_hold(f'robot state invalid in OBSERVE: {err_robot}')
            return
        if not self.latest_robot_state.ready or self.latest_robot_state.busy:
            return

        if self.mode == 'fixed':
            self._set_state(State.SELECT, 'fixed mode ready')
            return

        ok_scene, _err_scene = validate_scene_basic(
            self.latest_scene, self.calibration_id, now_sec, self.scene_max_age_sec
        )
        if not ok_scene or not self.latest_scene.grid_visible:
            return
        # Ensure we use a scene newer than any previous clear_of_scene timestamp
        if self.clear_received_ros_sec > 0.0:
            if stamp_to_sec(self.latest_scene.header.stamp) <= self.clear_received_ros_sec:
                return
        self._set_state(State.SELECT, 'fresh unoccluded scene available')

    def _step_select(self) -> None:
        idx = self.confirmed_layers
        expected_label = self.order[idx]
        now_sec = self._now_ros_sec()

        if self.mode == 'fixed':
            x_m = self.fixed_picks_x_m[idx]
            y_m = self.fixed_picks_y_m[idx]
            edge_rad = self.fixed_picks_edge_rad[idx]
            delta_yaw = compute_delta_yaw(edge_rad, self.target_edge_rad)
            stamp = self.get_clock().now().to_msg()
            self.selected_goal_info = {
                'stamp': stamp,
                'label': expected_label,
                'layer': idx + 1,
                'cell': 0,
                'x_m': x_m,
                'y_m': y_m,
                'edge_rad': edge_rad,
                'delta_yaw_rad': delta_yaw,
                'select_duration_s': max(0.0, time.monotonic() - self.observe_start_mono),
            }
            self._set_state(State.DISPATCH, f'fixed target {expected_label} layer {idx + 1}')
            return

        ok_scene, err_scene = validate_scene_basic(
            self.latest_scene, self.calibration_id, now_sec, self.scene_max_age_sec
        )
        if not ok_scene or not self.latest_scene.grid_visible:
            self._set_state(State.OBSERVE, f're-observing: {err_scene or "occluded"}')
            return

        target, err = select_unique_target(
            self.latest_scene.targets, expected_label, self.min_confidence
        )
        if target is None:
            self.get_logger().warn(f'[SELECT] {err}; returning to OBSERVE (no layer skip)')
            self._set_state(State.OBSERVE, err)
            return

        delta_yaw = compute_delta_yaw(target.edge_rad, self.target_edge_rad)
        self.selected_goal_info = {
            'stamp': self.latest_scene.header.stamp,
            'label': expected_label,
            'layer': idx + 1,
            'cell': int(target.cell),
            'x_m': float(target.x_m),
            'y_m': float(target.y_m),
            'edge_rad': float(target.edge_rad),
            'delta_yaw_rad': float(delta_yaw),
            'select_duration_s': max(0.0, time.monotonic() - self.observe_start_mono),
        }
        self._set_state(
            State.DISPATCH,
            f'selected {expected_label} layer={idx + 1} cell={target.cell} '
            f'xy=({target.x_m:.3f},{target.y_m:.3f}) delta_yaw={math.degrees(delta_yaw):+.1f}deg',
        )

    def _step_dispatch(self) -> None:
        if self.in_flight:
            self._enter_hold('dispatch attempted while another action is already in flight')
            return
        if self.selected_goal_info is None:
            self._set_state(State.OBSERVE, 'missing selected_goal_info')
            return
        if not self.pick_place_client.server_is_ready():
            self._enter_hold('PickPlace action server unavailable at DISPATCH')
            return

        info = self.selected_goal_info
        self.selected_goal_info = None

        self.attempt_seq += 1
        attempt_id = f'{self.round_id}-{self.attempt_seq:02d}'

        # Mark in-flight BEFORE sending goal asynchronously (per manual Section 06)
        self.in_flight = True
        self.active_attempt_id = attempt_id
        self.action_dispatch_mono = time.monotonic()
        self.pending_result = None
        self.pending_result_status = None
        self.verify_start_mono = 0.0

        self.active_record = AttemptRecord(
            round_id=self.round_id,
            attempt_id=attempt_id,
            layer=info['layer'],
            label=info['label'],
            cell=info['cell'],
            calibration_id=self.calibration_id,
            x_m=info['x_m'],
            y_m=info['y_m'],
            edge_rad=info['edge_rad'],
            delta_yaw_rad=info['delta_yaw_rad'],
            select_duration_s=info['select_duration_s'],
            dispatch_mono=self.action_dispatch_mono,
        )

        goal = PickPlace.Goal()
        goal.header.stamp = info['stamp']
        goal.header.frame_id = 'table'
        goal.calibration_id = self.calibration_id
        goal.attempt_id = attempt_id
        goal.label = info['label']
        goal.layer = int(info['layer'])
        goal.pick_x_m = info['x_m']
        goal.pick_y_m = info['y_m']
        goal.place_x_m = self.place_x_m
        goal.place_y_m = self.place_y_m
        goal.delta_yaw_rad = info['delta_yaw_rad']

        self.get_logger().info(
            f'[DISPATCH] {attempt_id} layer={goal.layer} label={goal.label} '
            f'pick=({goal.pick_x_m:.3f},{goal.pick_y_m:.3f}) '
            f'place=({goal.place_x_m:.3f},{goal.place_y_m:.3f}) '
            f'delta_yaw={math.degrees(goal.delta_yaw_rad):+.1f}deg'
        )
        self._set_state(State.EXECUTING, f'sent goal {attempt_id}')

        send_future = self.pick_place_client.send_goal_async(
            goal, feedback_callback=lambda fb, aid=attempt_id: self._on_feedback(aid, fb)
        )
        send_future.add_done_callback(
            lambda fut, aid=attempt_id: self._on_goal_response(aid, fut)
        )

    def _on_goal_response(self, attempt_id: str, future) -> None:
        if attempt_id != self.active_attempt_id:
            self.get_logger().warn(f'Ignoring stale goal response for {attempt_id}')
            return
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._enter_hold(f'send_goal_async failed for {attempt_id}: {exc}', finalize_record=True)
            return

        if not goal_handle.accepted:
            if self.active_record is not None:
                self.active_record.result_code = 'REJECTED'
            self._enter_hold(f'goal {attempt_id} rejected by C', finalize_record=True)
            return

        self.active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, aid=attempt_id: self._on_result(aid, fut)
        )

    def _on_feedback(self, attempt_id: str, feedback_msg) -> None:
        fb = feedback_msg.feedback
        if attempt_id != self.active_attempt_id:
            self.get_logger().info(f'Late feedback ignored for {attempt_id}: phase={fb.phase}')
            return
        if self.active_record is not None:
            self.active_record.record_phase(fb.phase, time.monotonic(), fb.vacuum)
        self.get_logger().info(
            f'[FEEDBACK] {attempt_id} phase={fb.phase} vacuum={fb.vacuum}'
        )

    def _on_result(self, attempt_id: str, future) -> None:
        if attempt_id != self.active_attempt_id:
            self.get_logger().warn(f'Ignoring late result for old attempt {attempt_id}')
            return
        try:
            wrapped = future.result()
        except Exception as exc:
            self._enter_hold(f'get_result_async failed for {attempt_id}: {exc}', finalize_record=True)
            return

        now_mono = time.monotonic()
        if self.active_record is not None:
            self.active_record.finish_active_phase(now_mono)
            self.active_record.result_code = wrapped.result.code or 'UNKNOWN'

        self.pending_result_status = wrapped.status
        self.pending_result = wrapped.result
        self.clear_received_ros_sec = self._now_ros_sec()
        self.verify_start_mono = now_mono
        self.in_flight = False
        self.active_goal_handle = None

        self.get_logger().info(
            f'[RESULT] {attempt_id} status={wrapped.status} code={wrapped.result.code!r} '
            f'released={wrapped.result.released} clear={wrapped.result.clear_of_scene} '
            f'detail={wrapped.result.detail!r}'
        )
        self._set_state(State.VERIFY, f'received result for {attempt_id}')

    def _step_executing(self) -> None:
        elapsed = time.monotonic() - self.action_dispatch_mono
        if elapsed > self.execute_timeout_sec:
            if self.active_goal_handle is not None:
                self.active_goal_handle.cancel_goal_async()
            if self.active_record is not None:
                self.active_record.result_code = 'TIMEOUT'
            self._enter_hold(
                f'action {self.active_attempt_id} timed out after {elapsed:.1f}s',
                finalize_record=True,
            )

    def _step_verify(self) -> None:
        if self.pending_result is None or self.active_record is None:
            self._enter_hold('entered VERIFY without pending result')
            return

        res = self.pending_result
        terminal_ok = self.pending_result_status == GoalStatus.STATUS_SUCCEEDED
        expected_label = self.order[self.confirmed_layers]
        expected_prev_top = 'EMPTY' if self.confirmed_layers == 0 else self.order[self.confirmed_layers - 1]
        now_mono = time.monotonic()
        verify_elapsed = now_mono - self.verify_start_mono

        # Fixed mode verification (Stage 2 without camera)
        if self.mode == 'fixed':
            if res.attempt_id != self.active_attempt_id:
                self._enter_hold(f'attempt_id mismatch in fixed mode: {res.attempt_id}', finalize_record=True)
                return
            if not res.clear_of_scene:
                self._enter_hold('fixed mode: clear_of_scene=false', finalize_record=True)
                return
            if res.code == 'OK' and terminal_ok and res.released:
                self._commit_layer('fixed mode OK', 'UNKNOWN', 'UNKNOWN')
                return
            vac_ok_fixed = self.latest_robot_state is not None and (
                self.latest_robot_state.vacuum == 'EMPTY'
                or (
                    self.allow_retry_on_unknown_vacuum
                    and self.latest_robot_state.vacuum == 'UNKNOWN'
                )
            )
            if (
                res.code == 'NO_PICK'
                and vac_ok_fixed
                and self.retries_for_current_layer < self.max_retries_per_layer
            ):
                self._reobserve_for_retry('fixed mode NO_PICK retry', 'UNKNOWN', 'UNKNOWN')
                return
            self._enter_hold(
                f'fixed mode failure: code={res.code!r}, detail={res.detail!r}',
                finalize_record=True,
            )
            return

        # Vision mode verification
        now_sec = self._now_ros_sec()
        post_scene = None
        scene_is_post_clear = False
        if self.latest_scene is not None:
            ok_scene, _ = validate_scene_basic(
                self.latest_scene, self.calibration_id, now_sec, self.scene_max_age_sec
            )
            if ok_scene:
                post_scene = self.latest_scene
                scene_is_post_clear = (
                    stamp_to_sec(self.latest_scene.header.stamp) > self.clear_received_ros_sec
                )

        robot_vac = (
            self.latest_robot_state.vacuum if self.latest_robot_state is not None else 'UNKNOWN'
        )
        decision, reason = evaluate_post_vision(
            active_attempt_id=self.active_attempt_id,
            result_attempt_id=res.attempt_id,
            result_code=res.code,
            terminal_succeeded=terminal_ok,
            released=res.released,
            clear_of_scene=res.clear_of_scene,
            expected_label=expected_label,
            expected_prev_top=expected_prev_top,
            post_scene=post_scene,
            scene_is_post_clear=scene_is_post_clear,
            robot_vacuum=robot_vac,
            retry_budget_left=(self.retries_for_current_layer < self.max_retries_per_layer),
            min_confidence=self.min_confidence,
            allow_retry_on_unknown_vacuum=self.allow_retry_on_unknown_vacuum,
        )

        if decision == 'IGNORE':
            self.get_logger().warn(f'[VERIFY] IGNORE: {reason}')
            return

        if decision == 'WAIT':
            if verify_elapsed > self.verify_timeout_sec:
                if post_scene is not None:
                    self.active_record.top_label = post_scene.top_label or 'UNKNOWN'
                    self.active_record.stack_check = post_scene.stack_check or 'UNKNOWN'
                self._enter_hold(
                    f'VERIFY timeout ({verify_elapsed:.1f}s): {reason}',
                    finalize_record=True,
                )
            return

        top_lbl = post_scene.top_label if post_scene is not None else 'UNKNOWN'
        stk_chk = post_scene.stack_check if post_scene is not None else 'UNKNOWN'

        if decision == 'COMMIT':
            self._commit_layer(reason, top_lbl, stk_chk)
        elif decision == 'REOBSERVE':
            self._reobserve_for_retry(reason, top_lbl, stk_chk)
        else:
            self.active_record.top_label = top_lbl
            self.active_record.stack_check = stk_chk
            self._enter_hold(reason, finalize_record=True)

    def _commit_layer(self, reason: str, top_label: str, stack_check: str) -> None:
        now_mono = time.monotonic()
        rec = self.active_record
        if rec is not None:
            rec.verify_duration_s = max(0.0, now_mono - self.verify_start_mono)
            rec.top_label = top_label
            rec.stack_check = stack_check
            rec.committed = True
            rec.fail_reason = ''
            csv_path = append_attempt_csv(self.log_dir, rec)
            self.get_logger().info(f'[LOG] saved attempt {rec.attempt_id} -> {csv_path}')

        self.confirmed_layers += 1
        self.retries_for_current_layer = 0
        self.active_record = None
        self.active_attempt_id = ''
        self.pending_result = None
        self.pending_result_status = None

        self.get_logger().info(
            f'[COMMIT] confirmed_layers={self.confirmed_layers}/{len(self.order)} ({reason})'
        )
        if self.confirmed_layers >= len(self.order):
            self._set_state(
                State.DONE,
                f'all {len(self.order)} layers stacked in {self._elapsed_round_sec():.2f}s',
            )
        else:
            self._set_state(State.OBSERVE, f'proceed to layer {self.confirmed_layers + 1}')

    def _reobserve_for_retry(self, reason: str, top_label: str, stack_check: str) -> None:
        now_mono = time.monotonic()
        rec = self.active_record
        if rec is not None:
            rec.verify_duration_s = max(0.0, now_mono - self.verify_start_mono)
            rec.top_label = top_label
            rec.stack_check = stack_check
            rec.committed = False
            rec.fail_reason = reason
            append_attempt_csv(self.log_dir, rec)

        self.retries_for_current_layer += 1
        self.active_record = None
        self.active_attempt_id = ''
        self.pending_result = None
        self.pending_result_status = None
        self.get_logger().warn(
            f'[RETRY] keeping layer={self.confirmed_layers + 1} '
            f'(retry {self.retries_for_current_layer}/{self.max_retries_per_layer}): {reason}'
        )
        self._set_state(State.OBSERVE, reason)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StackingManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
