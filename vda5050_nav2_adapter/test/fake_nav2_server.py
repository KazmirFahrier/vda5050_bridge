#!/usr/bin/env python3
# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
"""
A stand-in for Nav2: accepts every NavigateToPose goal and succeeds after a delay.

The delay is FAKE_NAV_DELAY seconds (default 0.5). A goal that is cancelled
meanwhile ends at once, as with the real one. What happens to each goal is
printed, so that a test can check it.
"""

import os
import time

from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class FakeNav2(Node):

    def __init__(self):
        super().__init__('fake_nav2')
        # Reentrant, with several threads: a cancel request must get through
        # while a goal is being executed.
        self._server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self.execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _goal: CancelResponse.ACCEPT)

    def execute(self, goal_handle):
        pose = goal_handle.request.pose.pose.position
        where = f'({pose.x:.1f}, {pose.y:.1f})'
        print(f'driving to {where}', flush=True)
        arrival = time.monotonic() + float(os.environ.get('FAKE_NAV_DELAY', '0.5'))
        while time.monotonic() < arrival:
            if goal_handle.is_cancel_requested:
                print(f'cancelled on the way to {where}', flush=True)
                goal_handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.02)
        print(f'arrived at {where}', flush=True)
        goal_handle.succeed()
        return NavigateToPose.Result()


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeNav2(), executor=MultiThreadedExecutor(num_threads=4))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
