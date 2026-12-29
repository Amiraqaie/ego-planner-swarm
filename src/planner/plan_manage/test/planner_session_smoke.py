"""Run inside a network-isolated ROS container with the workspace sourced."""
import os
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point
from px4_msgs.msg import VehicleStatus
from quadrotor_msgs.msg import PositionCommand
from traj_utils.msg import Bspline, GoalBoundary


def main():
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="187")
    rclpy.init()
    node = rclpy.create_node("planner_session_test")
    prefix = f"/session_test_{os.getpid()}"
    paths = ["planning/bspline", "ego/new_goal", "position_cmd", "fmu/out/vehicle_status"]
    spline = node.create_publisher(Bspline, prefix + "/" + paths[0], 10)
    notice = node.create_publisher(GoalBoundary, prefix + "/" + paths[1], 10)
    status = node.create_publisher(VehicleStatus, prefix + "/" + paths[3], 10)
    commands = []
    node.create_subscription(PositionCommand, prefix + "/" + paths[2],
                             lambda cmd: commands.append((cmd.trajectory_id, cmd.position.x)), 20)
    vehicle = VehicleStatus(nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD)
    node.create_timer(0.05, lambda: status.publish(vehicle))

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def send(session, number, x, order=3):
        spline.publish(Bspline(planner_session=session, traj_id=number,
                               goal_reference_traj_id=number, order=order,
                               start_time=node.get_clock().now().to_msg(),
                               knots=[float(i) for i in range(-3, 7)],
                               pos_pts=[Point(x=float(x)) for _ in range(6)],
                               yaw_pts=[0.0]))

    def expect(number, x):
        spin(0.2)
        commands.clear()
        spin(0.15)
        assert commands and all(i == number and abs(v-x) < 1e-6 for i, v in commands), commands

    server = get_package_prefix("ego_planner") + "/lib/ego_planner/traj_server"
    args = [server, "--ros-args",
            "-p", "px4/require_offboard:=true", "-r", "__ns:=" + prefix]
    for path in paths[1:]:
        args.extend(["-r", f"/{path}:={prefix}/{path}"])
    proc = subprocess.Popen(args)
    try:
        spin(2)
        send(100, 1224, 1)
        expect(1224, 1)
        send(200, 1, 2)  # Restart, hold or recovery spline arrives first.
        expect(1, 2)
        notice.publish(GoalBoundary(planner_session=100, trajectory_id=9000))
        send(100, 9001, 3)
        send(200, 1, 4)
        send(300, 1, 5, order=2)  # Invalid data cannot advance the session.
        expect(1, 2)
        send(200, 2, 6)
        expect(2, 6)
        notice.publish(GoalBoundary(planner_session=300, trajectory_id=1))
        spin(0.2)
        commands.clear()
        send(200, 9999, 7)
        send(300, 1, 8)
        spin(0.2)
        assert not commands, commands
        send(300, 2, 9)
        expect(2, 9)
        print("Planner session checks passed")
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5)
        assert proc.returncode == 0, proc.returncode
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
