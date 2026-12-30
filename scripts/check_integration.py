#!/usr/bin/env python3
"""Live ROS 2 integration precheck tool for Role D (stacking_manager).

Verifies that B (/blocks/scene) and C (/robot/state, /robot/pick_place) match
the stacking_interfaces contract before starting a real or simulated run.

Usage:
  python3 scripts/check_integration.py --mode fixed --calibration-id C_MOCK_01
  python3 scripts/check_integration.py --mode vision --calibration-id cal_v1
"""

import argparse
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from stacking_interfaces.action import PickPlace
from stacking_interfaces.msg import RobotState, TableScene

from stacking_manager.logic import (
    VALID_LABELS,
    select_unique_target,
    stamp_to_sec,
    validate_robot_state,
    validate_scene_basic,
)


def main() -> int:
    parser = argparse.ArgumentParser(description='Check ROS 2 A/B/C/D integration health.')
    parser.add_argument('--mode', choices=['vision', 'fixed'], default='vision')
    parser.add_argument('--calibration-id', default='cal_v1')
    parser.add_argument('--timeout', type=float, default=4.0)
    parser.add_argument('--max-age', type=float, default=2.0)
    parser.add_argument('--min-confidence', type=float, default=0.5)
    args = parser.parse_args()

    rclpy.init()
    node = Node('integration_precheck')
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    latest_state = [None]
    latest_scene = [None]
    node.create_subscription(RobotState, '/robot/state', lambda m: latest_state.__setitem__(0, m), qos)
    node.create_subscription(TableScene, '/blocks/scene', lambda m: latest_scene.__setitem__(0, m), qos)
    action_client = ActionClient(node, PickPlace, '/robot/pick_place')

    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        state_ready = latest_state[0] is not None
        action_ready = action_client.server_is_ready()
        scene_ready = (args.mode == 'fixed') or (latest_scene[0] is not None)
        if state_ready and action_ready and scene_ready:
            break

    now_sec = float(node.get_clock().now().nanoseconds) * 1e-9
    ok_all = True

    def report(status: str, item: str, detail: str) -> None:
        nonlocal ok_all
        if status == 'FAIL':
            ok_all = False
        print(f'[{status:4s}] {item:24s} {detail}')

    # 1. Check /robot/pick_place action server
    if action_client.server_is_ready():
        report('PASS', '/robot/pick_place', 'action server online')
    else:
        report('FAIL', '/robot/pick_place', 'action server NOT available')

    # 2. Check /robot/state
    st = latest_state[0]
    if st is None:
        report('FAIL', '/robot/state', 'no message received within timeout')
    else:
        ok_st, err_st = validate_robot_state(st, now_sec, args.max_age)
        age = now_sec - stamp_to_sec(st.header.stamp)
        if ok_st and st.ready and not st.busy:
            report(
                'PASS',
                '/robot/state',
                f'ready={st.ready} busy={st.busy} vacuum={st.vacuum} age={age:.2f}s',
            )
        else:
            report(
                'FAIL',
                '/robot/state',
                f'{err_st or "not idle/ready"} (ready={st.ready}, busy={st.busy}, '
                f'vacuum={st.vacuum}, fault={st.fault!r}, age={age:.2f}s)',
            )

    # 3. Check /blocks/scene in vision mode
    if args.mode == 'vision':
        sc = latest_scene[0]
        if sc is None:
            report('FAIL', '/blocks/scene', 'no message received within timeout')
        else:
            ok_sc, err_sc = validate_scene_basic(sc, args.calibration_id, now_sec, args.max_age)
            age = now_sec - stamp_to_sec(sc.header.stamp)
            if ok_sc:
                report(
                    'PASS',
                    '/blocks/scene',
                    f'frame={sc.header.frame_id} cal={sc.calibration_id} '
                    f'visible={sc.grid_visible} top={sc.top_label} '
                    f'stack_check={sc.stack_check} age={age:.2f}s',
                )
            else:
                report('FAIL', '/blocks/scene', f'{err_sc} (age={age:.2f}s)')

            for lbl in ('QR', 'ARM', 'CHIP', 'LOGO'):
                tgt, err = select_unique_target(sc.targets, lbl, args.min_confidence)
                if tgt is not None:
                    report(
                        'PASS',
                        f'target:{lbl}',
                        f'cell={tgt.cell} xy=({tgt.x_m:.3f},{tgt.y_m:.3f})m '
                        f'edge={tgt.edge_rad:+.3f}rad conf={tgt.confidence:.2f}',
                    )
                else:
                    report('WARN', f'target:{lbl}', err)

    node.destroy_node()
    rclpy.shutdown()
    print('---')
    print('PRECHECK RESULT:', 'ALL PASSED' if ok_all else 'FAILED (check items above)')
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
