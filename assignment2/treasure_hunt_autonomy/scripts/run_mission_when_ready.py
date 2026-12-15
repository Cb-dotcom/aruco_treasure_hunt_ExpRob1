#!/usr/bin/env python3
"""Wait for all required ROS interfaces before executing the mission controller."""
import subprocess
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from treasure_hunt_interfaces.srv import GetClue


REQUIRED_LIFECYCLE_NODES = (
    '/map_server', '/planner_server', '/controller_server', '/bt_navigator'
)
REQUIRED_PERFORMERS = {
    'move_to_executor', 'search_marker_executor', 'read_clue_executor',
    'pick_key_executor', 'claim_treasure_executor'
}


def main():
    rclpy.init()
    node = Node('treasure_mission_readiness')
    states = {
        name: node.create_client(GetState, f'{name}/get_state')
        for name in REQUIRED_LIFECYCLE_NODES
    }
    navigator = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    oracle = node.create_client(GetClue, '/get_clue')
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    deadline = time.monotonic() + 180.0
    last_notice = 0.0
    ready = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
            missing = []
            for name, client in states.items():
                if not client.service_is_ready():
                    missing.append(f'{name} lifecycle service')
                    continue
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.5)
                try:
                    response = future.result() if future.done() else None
                except Exception:
                    response = None
                if response is None or response.current_state.id != 3:
                    missing.append(f'{name} active')
            if not navigator.server_is_ready():
                missing.append('/navigate_to_pose action')
            if not oracle.service_is_ready():
                missing.append('/get_clue oracle')
            if not tf_buffer.can_transform('map', 'link_chassis', Time()):
                missing.append('map -> link_chassis transform')
            present = set(node.get_node_names())
            missing.extend(sorted(REQUIRED_PERFORMERS - present))
            if not missing:
                ready = True
                node.get_logger().info('All prerequisites ready; starting autonomous mission')
                break
            if time.monotonic() - last_notice > 10:
                node.get_logger().info('Waiting for: ' + ', '.join(missing))
                last_notice = time.monotonic()
            time.sleep(1)
    finally:
        del tf_listener
        node.destroy_node()
        rclpy.shutdown()
    if not ready:
        print('Mission NOT launched: prerequisites did not become ready.', flush=True)
        raise SystemExit(1)
    raise SystemExit(subprocess.call(['ros2', 'run', 'treasure_hunt_autonomy', 'mission_controller']))


if __name__ == '__main__':
    main()
