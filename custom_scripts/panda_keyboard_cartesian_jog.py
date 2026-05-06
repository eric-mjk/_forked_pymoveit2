#!/usr/bin/env python3

import select
import sys
import termios
from threading import Thread
import time
import tty

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from pymoveit2 import MoveIt2, MoveIt2State
from pymoveit2.robots import panda as robot


DEFAULT_BASE_LINK = "panda_link0"
DEFAULT_END_EFFECTOR_LINK = "panda_link8"
DEFAULT_MOVE_GROUP = "panda_arm"


def read_key(timeout_sec=0.05):
    if select.select([sys.stdin], [], [], timeout_sec)[0]:
        return sys.stdin.read(1).lower()
    return None


def keyboard_worker(key_state, valid_keys, stop_requested):
    while not stop_requested():
        key = read_key()
        if key in valid_keys:
            key_state["latest"] = key
        elif key == "q":
            key_state["quit"] = True


def wait_for_current_pose(node, moveit2, timeout_sec):
    future = moveit2.compute_fk_async()
    if future is None:
        return None

    deadline = time.monotonic() + timeout_sec
    rate = node.create_rate(100.0)
    while rclpy.ok() and not future.done():
        if time.monotonic() > deadline:
            future.cancel()
            node.get_logger().warn("Timed out while computing current EE pose.")
            return None
        rate.sleep()

    return moveit2.get_compute_fk_result(future)


def wait_until_motion_done(node, moveit2, key_state, timeout_sec):
    deadline = time.monotonic() + timeout_sec
    rate = node.create_rate(20.0)
    while rclpy.ok() and moveit2.query_state() != MoveIt2State.IDLE:
        if key_state["quit"]:
            moveit2.cancel_execution()
            return False
        if time.monotonic() > deadline:
            node.get_logger().warn("Timed out waiting for motion to finish.")
            moveit2.cancel_execution()
            return False
        rate.sleep()
    return True


def plan_and_execute_pose(
    node,
    moveit2,
    position,
    quat_xyzw,
    frame_id,
    target_link,
    cartesian,
    cartesian_max_step,
    cartesian_fraction_threshold,
    plan_timeout_sec,
):
    future = moveit2.plan_async(
        position=position,
        quat_xyzw=quat_xyzw,
        frame_id=frame_id,
        target_link=target_link,
        start_joint_state=moveit2.joint_state,
        cartesian=cartesian,
        max_step=cartesian_max_step,
    )
    if future is None:
        return False

    deadline = time.monotonic() + plan_timeout_sec
    rate = node.create_rate(100.0)
    while rclpy.ok() and not future.done():
        if time.monotonic() > deadline:
            future.cancel()
            node.get_logger().warn("Timed out while planning the EE jog.")
            return False
        rate.sleep()

    trajectory = moveit2.get_trajectory(
        future,
        cartesian=cartesian,
        cartesian_fraction_threshold=cartesian_fraction_threshold,
    )
    if trajectory is None:
        return False

    moveit2.execute(trajectory)
    return True


def main():
    rclpy.init()
    node = Node("custom_panda_keyboard_cartesian_jog")

    node.declare_parameter("planner_id", "RRTConnectkConfigDefault")
    node.declare_parameter("base_link_name", DEFAULT_BASE_LINK)
    node.declare_parameter("end_effector_name", DEFAULT_END_EFFECTOR_LINK)
    node.declare_parameter("group_name", DEFAULT_MOVE_GROUP)
    node.declare_parameter("max_velocity", 0.2)
    node.declare_parameter("max_acceleration", 0.2)
    node.declare_parameter("step_meters", 0.03)
    node.declare_parameter("cartesian", False)
    node.declare_parameter("cartesian_max_step", 0.005)
    node.declare_parameter("cartesian_fraction_threshold", 0.0)
    node.declare_parameter("cartesian_jump_threshold", 0.0)
    node.declare_parameter("cartesian_avoid_collisions", True)
    node.declare_parameter("poll_hz", 20.0)
    node.declare_parameter("fk_timeout_sec", 1.0)
    node.declare_parameter("plan_timeout_sec", 3.0)
    node.declare_parameter("execute_timeout_sec", 5.0)

    callback_group = ReentrantCallbackGroup()
    group_name = node.get_parameter("group_name").value
    base_link_name = node.get_parameter("base_link_name").value
    end_effector_name = node.get_parameter("end_effector_name").value
    moveit2 = MoveIt2(
        node=node,
        joint_names=robot.joint_names(),
        base_link_name=base_link_name,
        end_effector_name=end_effector_name,
        group_name=group_name,
        callback_group=callback_group,
    )

    moveit2.planner_id = node.get_parameter("planner_id").value
    moveit2.max_velocity = node.get_parameter("max_velocity").value
    moveit2.max_acceleration = node.get_parameter("max_acceleration").value
    moveit2.cartesian_jump_threshold = node.get_parameter("cartesian_jump_threshold").value
    moveit2.cartesian_avoid_collisions = node.get_parameter(
        "cartesian_avoid_collisions"
    ).value

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    node.get_logger().info("Waiting for joint states...")
    rate = node.create_rate(10.0)
    while rclpy.ok() and moveit2.joint_state is None:
        rate.sleep()

    step = float(node.get_parameter("step_meters").value)
    cartesian = bool(node.get_parameter("cartesian").value)
    cartesian_max_step = float(node.get_parameter("cartesian_max_step").value)
    cartesian_fraction_threshold = float(
        node.get_parameter("cartesian_fraction_threshold").value
    )
    fk_timeout_sec = float(node.get_parameter("fk_timeout_sec").value)
    plan_timeout_sec = float(node.get_parameter("plan_timeout_sec").value)
    execute_timeout_sec = float(node.get_parameter("execute_timeout_sec").value)

    key_to_delta = {
        "w": (step, 0.0, 0.0),
        "s": (-step, 0.0, 0.0),
        "a": (0.0, step, 0.0),
        "d": (0.0, -step, 0.0),
        "r": (0.0, 0.0, step),
        "f": (0.0, 0.0, -step),
    }

    node.get_logger().info(
        "Keyboard Cartesian jog ready. "
        f"Planning group '{group_name}', EE '{end_effector_name}', frame '{base_link_name}'. "
        "Use w/s = +/-X, a/d = +/-Y, r/f = +/-Z, q = quit. "
        f"cartesian={cartesian}."
    )

    old_terminal_settings = termios.tcgetattr(sys.stdin)
    key_state = {"latest": None, "quit": False}
    stop_keyboard = False
    try:
        tty.setcbreak(sys.stdin.fileno())
        keyboard_thread = Thread(
            target=keyboard_worker,
            daemon=True,
            args=(key_state, set(key_to_delta), lambda: stop_keyboard),
        )
        keyboard_thread.start()

        poll_rate = node.create_rate(float(node.get_parameter("poll_hz").value))
        while rclpy.ok():
            if key_state["quit"]:
                break

            key = key_state["latest"]
            key_state["latest"] = None
            if key is None:
                poll_rate.sleep()
                continue

            current_pose = wait_for_current_pose(node, moveit2, fk_timeout_sec)
            if current_pose is None:
                node.get_logger().warn("Could not compute current end-effector pose.")
                continue

            dx, dy, dz = key_to_delta[key]
            position = current_pose.pose.position
            orientation = current_pose.pose.orientation
            target_position = (
                position.x + dx,
                position.y + dy,
                position.z + dz,
            )
            target_quat_xyzw = (
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            )

            node.get_logger().info(
                "Jogging EE to "
                f"x={target_position[0]:.3f}, "
                f"y={target_position[1]:.3f}, "
                f"z={target_position[2]:.3f}"
            )
            planned = plan_and_execute_pose(
                node=node,
                moveit2=moveit2,
                position=target_position,
                quat_xyzw=target_quat_xyzw,
                frame_id=base_link_name,
                target_link=end_effector_name,
                cartesian=cartesian,
                cartesian_max_step=cartesian_max_step,
                cartesian_fraction_threshold=cartesian_fraction_threshold,
                plan_timeout_sec=plan_timeout_sec,
            )
            if not planned:
                node.get_logger().warn("Jog was not planned/executed.")
                continue

            if wait_until_motion_done(
                node, moveit2, key_state, execute_timeout_sec
            ):
                node.get_logger().info("Ready for next key.")
    finally:
        stop_keyboard = True
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_terminal_settings)
        rclpy.shutdown()
        executor_thread.join()


if __name__ == "__main__":
    main()
