"""Mock B (TableScene) + Mock C (RobotState + PickPlace ActionServer) for offline D testing.

Supported scenarios (parameter `scenario`):
  - normal          : all 4 blocks succeed cleanly
  - no_pick_then_ok : layer 2 (ARM) fails once with NO_PICK (vacuum=EMPTY, scene unchanged), then succeeds on retry
  - dropped         : layer 2 fails with DROPPED -> D must enter HOLD without incrementing layer
  - occlusion       : after layer 1 completes, grid_visible stays False for 1.0s then becomes True -> D waits then commits
  - unstable_stack  : after layer 1 completes, stack_check becomes UNSTABLE -> D must enter HOLD
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from stacking_interfaces.action import PickPlace
from stacking_interfaces.msg import RobotState, TableScene, Target


class MockEnvNode(Node):
    def __init__(self) -> None:
        super().__init__('mock_env_node')

        self.declare_parameter('scenario', 'normal')
        self.declare_parameter('calibration_id', 'cal_v1')
        self.declare_parameter('phase_delay_sec', 0.08)

        self.scenario = str(self.get_parameter('scenario').value).strip()
        self.calibration_id = str(self.get_parameter('calibration_id').value).strip()
        self.phase_delay_sec = float(self.get_parameter('phase_delay_sec').value)

        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()

        # Simulated tabletop world matching manual Section 09 example angles (+30, -12, +80, -5 deg)
        self.remaining = {
            'QR': {'cell': 2, 'x_m': 0.075, 'y_m': 0.125, 'edge_rad': math.radians(30.0)},
            'ARM': {'cell': 4, 'x_m': 0.025, 'y_m': 0.075, 'edge_rad': math.radians(-12.0)},
            'CHIP': {'cell': 5, 'x_m': 0.075, 'y_m': 0.075, 'edge_rad': math.radians(80.0)},
            'LOGO': {'cell': 8, 'x_m': 0.075, 'y_m': 0.025, 'edge_rad': math.radians(-5.0)},
        }
        self.stack = []
        self.grid_visible = True
        self.stack_check = 'CONSISTENT'
        self.occlusion_until_mono = 0.0

        self.robot_ready = True
        self.robot_busy = False
        self.robot_vacuum = 'EMPTY'
        self.robot_fault = ''
        self.seen_attempts = set()
        self.layer2_attempts = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.scene_pub = self.create_publisher(TableScene, '/blocks/scene', qos)
        self.state_pub = self.create_publisher(RobotState, '/robot/state', qos)

        self.action_server = ActionServer(
            self,
            PickPlace,
            '/robot/pick_place',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self.cb_group,
        )

        self.pub_timer = self.create_timer(0.1, self._publish_world, callback_group=self.cb_group)
        self.get_logger().info(
            f'mock_env_node started: scenario={self.scenario}, cal={self.calibration_id}'
        )

    def _publish_world(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        now_mono = time.monotonic()

        with self._lock:
            visible = self.grid_visible and (now_mono >= self.occlusion_until_mono)
            scene = TableScene()
            scene.header.stamp = now_msg
            scene.header.frame_id = 'table'
            scene.calibration_id = self.calibration_id
            scene.grid_visible = visible
            scene.top_label = self.stack[-1] if self.stack else 'EMPTY'
            scene.stack_check = self.stack_check

            for label, info in self.remaining.items():
                t = Target()
                t.label = label
                t.confidence = 0.95
                t.cell = int(info['cell'])
                t.x_m = float(info['x_m'])
                t.y_m = float(info['y_m'])
                t.edge_rad = float(info['edge_rad'])
                t.valid = True
                t.reason = ''
                scene.targets.append(t)

            state = RobotState()
            state.header.stamp = now_msg
            state.header.frame_id = 'table'
            state.ready = self.robot_ready
            state.busy = self.robot_busy
            state.vacuum = self.robot_vacuum
            state.fault = self.robot_fault

        self.scene_pub.publish(scene)
        self.state_pub.publish(state)

    def _goal_cb(self, goal_request: PickPlace.Goal) -> GoalResponse:
        with self._lock:
            if self.robot_busy or not self.robot_ready:
                self.get_logger().warn(f'Rejecting {goal_request.attempt_id}: robot busy')
                return GoalResponse.REJECT
            if goal_request.attempt_id in self.seen_attempts:
                self.get_logger().warn(f'Rejecting duplicate attempt_id {goal_request.attempt_id}')
                return GoalResponse.REJECT
            if goal_request.calibration_id != self.calibration_id:
                self.get_logger().warn(f'Rejecting {goal_request.attempt_id}: calibration mismatch')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        goal = goal_handle.request
        fb = PickPlace.Feedback()
        res = PickPlace.Result()
        res.attempt_id = goal.attempt_id

        with self._lock:
            self.seen_attempts.add(goal.attempt_id)
            self.robot_busy = True
            self.robot_ready = False
            self.grid_visible = False
            if goal.layer == 2:
                self.layer2_attempts += 1
            l2_try = self.layer2_attempts

        def send_fb(phase: str, vacuum: str) -> None:
            with self._lock:
                self.robot_vacuum = vacuum
            fb.phase = phase
            fb.vacuum = vacuum
            goal_handle.publish_feedback(fb)
            time.sleep(self.phase_delay_sec)

        send_fb('CHECK', 'EMPTY')
        send_fb('APPROACH', 'EMPTY')

        # Scenario: NO_PICK on first attempt of layer 2
        if self.scenario == 'no_pick_then_ok' and goal.layer == 2 and l2_try == 1:
            send_fb('SUCTION', 'EMPTY')
            send_fb('RETREAT', 'EMPTY')
            with self._lock:
                self.robot_busy = False
                self.robot_ready = True
                self.robot_vacuum = 'EMPTY'
                self.grid_visible = True
            goal_handle.abort()
            res.code = 'NO_PICK'
            res.detail = 'mock suction missed on first layer 2 try'
            res.released = False
            res.clear_of_scene = True
            return res

        send_fb('SUCTION', 'HELD')

        # Scenario: DROPPED during transfer on layer 2
        if self.scenario == 'dropped' and goal.layer == 2:
            send_fb('TRANSFER', 'EMPTY')
            send_fb('RETREAT', 'EMPTY')
            with self._lock:
                self.remaining.pop(goal.label, None)
                self.robot_busy = False
                self.robot_ready = True
                self.robot_vacuum = 'EMPTY'
                self.grid_visible = True
            goal_handle.abort()
            res.code = 'DROPPED'
            res.detail = 'mock block dropped during transfer'
            res.released = False
            res.clear_of_scene = True
            return res

        send_fb('TRANSFER', 'HELD')
        send_fb('PLACE', 'EMPTY')
        send_fb('RETREAT', 'EMPTY')

        with self._lock:
            self.remaining.pop(goal.label, None)
            self.stack.append(goal.label)
            if self.scenario == 'unstable_stack' and goal.layer == 1:
                self.stack_check = 'UNSTABLE'
            if self.scenario == 'occlusion' and goal.layer == 1:
                self.occlusion_until_mono = time.monotonic() + 1.0
            self.robot_busy = False
            self.robot_ready = True
            self.robot_vacuum = 'EMPTY'
            self.grid_visible = True

        goal_handle.succeed()
        res.code = 'OK'
        res.detail = f'mock placed {goal.label} at layer {goal.layer}'
        res.released = True
        res.clear_of_scene = True
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockEnvNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
