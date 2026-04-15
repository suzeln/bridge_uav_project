#!/usr/bin/env python3

import argparse
import csv
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Waypoint:
    """Simple local waypoint container used by the offboard follower."""

    waypoint_id: int
    segment: str
    layer: int
    x: float
    y: float
    z: float
    yaw_rad: float


def read_waypoint_csv(path: Path):
    """Read planner output and convert it into typed local waypoints."""
    rows = []
    with path.open() as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            rows.append(
                Waypoint(
                    waypoint_id=int(row["id"]),
                    segment=row["segment"],
                    layer=int(row["layer"]),
                    x=float(row["x"]),
                    y=float(row["y"]),
                    z=float(row["z"]),
                    yaw_rad=float(row["yaw_rad"]),
                )
            )
    return rows


def quaternion_from_yaw(yaw_rad: float):
    """Build a flat-yaw quaternion for PoseStamped setpoints."""
    half = yaw_rad * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def distance_3d(current_pose, waypoint: Waypoint):
    """Compute Euclidean distance from the current pose to the target waypoint."""
    dx = current_pose.pose.position.x - waypoint.x
    dy = current_pose.pose.position.y - waypoint.y
    dz = current_pose.pose.position.z - waypoint.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def distance_between_waypoints(start: Waypoint, end: Waypoint):
    """Compute Euclidean distance between two local waypoints."""
    dx = end.x - start.x
    dy = end.y - start.y
    dz = end.z - start.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def interpolate_waypoint(start: Waypoint, end: Waypoint, alpha: float):
    """Create an intermediate waypoint along the segment from start to end.

    This lets us enforce an approximate cruise speed by sending a sequence of
    smaller local position setpoints instead of one far-away target.
    """
    return Waypoint(
        waypoint_id=end.waypoint_id,
        segment=end.segment,
        layer=end.layer,
        x=start.x + (end.x - start.x) * alpha,
        y=start.y + (end.y - start.y) * alpha,
        z=start.z + (end.z - start.z) * alpha,
        yaw_rad=start.yaw_rad + (end.yaw_rad - start.yaw_rad) * alpha,
    )


def import_ros_dependencies():
    """Import ROS dependencies with a clear hint for Conda/system Python issues."""
    try:
        import rospy
        from geometry_msgs.msg import PoseStamped
        from mavros_msgs.msg import State
        from mavros_msgs.srv import CommandBool, SetMode
    except ModuleNotFoundError as exc:
        missing_module = exc.name or "a required ROS Python package"
        interpreter = Path(sys.executable).resolve()
        message = [
            f"Missing Python module: {missing_module}",
            f"Current interpreter: {interpreter}",
            "",
            "This usually means ROS Noetic packages are not available in the",
            "current Python environment.",
            "",
            "Try running with system Python:",
            f"  /usr/bin/python3 {Path(__file__).resolve()}",
        ]
        raise RuntimeError("\n".join(message)) from exc

    return rospy, PoseStamped, State, CommandBool, SetMode


def configure_ros_logging():
    """Keep ROS logs inside the project workspace."""
    project_root = Path(__file__).resolve().parents[1]
    ros_home = project_root / "logs" / "ros_home"
    ros_log_dir = ros_home / "log"
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("ROS_HOME", str(ros_home))
    os.environ.setdefault("ROS_LOG_DIR", str(ros_log_dir))


class OffboardFollower:
    """Follow local CSV waypoints using MAVROS offboard position setpoints."""

    def __init__(self, args):
        configure_ros_logging()
        (
            self.rospy,
            self.PoseStamped,
            self.State,
            self.CommandBool,
            self.SetMode,
        ) = import_ros_dependencies()

        self.args = args
        self.current_state = None
        self.current_pose = None

        if not self.rospy.core.is_initialized():
            self.rospy.init_node("bridge_scan_offboard_follower", anonymous=True, disable_signals=True)

        self.mavros_ns = args.mavros_ns.rstrip("/")
        self.state_topic = f"{self.mavros_ns}/state"
        self.pose_topic = f"{self.mavros_ns}/local_position/pose"
        self.setpoint_topic = f"{self.mavros_ns}/setpoint_position/local"
        self.arm_service_name = f"{self.mavros_ns}/cmd/arming"
        self.mode_service_name = f"{self.mavros_ns}/set_mode"

        self.state_sub = self.rospy.Subscriber(self.state_topic, self.State, self._state_cb)
        self.pose_sub = self.rospy.Subscriber(self.pose_topic, self.PoseStamped, self._pose_cb)
        self.setpoint_pub = self.rospy.Publisher(self.setpoint_topic, self.PoseStamped, queue_size=20)

        self.rospy.loginfo("Waiting for MAVROS state and local pose topics...")
        self._wait_for_topics()

        self.rospy.loginfo("Waiting for arming and mode services...")
        self.rospy.wait_for_service(self.arm_service_name, timeout=20.0)
        self.rospy.wait_for_service(self.mode_service_name, timeout=20.0)
        self.arm_client = self.rospy.ServiceProxy(self.arm_service_name, self.CommandBool)
        self.mode_client = self.rospy.ServiceProxy(self.mode_service_name, self.SetMode)

    def _state_cb(self, msg):
        self.current_state = msg

    def _pose_cb(self, msg):
        self.current_pose = msg

    def _wait_for_topics(self):
        start = self.rospy.Time.now()
        timeout = self.rospy.Duration(20.0)
        rate = self.rospy.Rate(10)
        while not self.rospy.is_shutdown():
            if self.current_state is not None and self.current_pose is not None:
                return
            if self.rospy.Time.now() - start > timeout:
                raise RuntimeError(
                    "Timed out waiting for MAVROS topics.\n"
                    f"Expected state topic: {self.state_topic}\n"
                    f"Expected pose topic: {self.pose_topic}"
                )
            rate.sleep()

    def build_pose(self, waypoint: Waypoint):
        """Build a local pose setpoint for one CSV waypoint."""
        msg = self.PoseStamped()
        msg.header.stamp = self.rospy.Time.now()
        msg.pose.position.x = waypoint.x
        msg.pose.position.y = waypoint.y
        msg.pose.position.z = waypoint.z
        qx, qy, qz, qw = quaternion_from_yaw(waypoint.yaw_rad)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def current_pose_as_waypoint(self):
        """Convert the current MAVROS local pose into a waypoint-like object."""
        current = self.current_pose.pose.position
        return Waypoint(
            waypoint_id=-1,
            segment="current_pose",
            layer=-1,
            x=current.x,
            y=current.y,
            z=current.z,
            yaw_rad=0.0,
        )

    def landing_waypoint(self, reference_waypoint: Waypoint):
        """Build a landing target on the bridge deck near the takeoff point."""
        return Waypoint(
            waypoint_id=999999,
            segment="landing",
            layer=-1,
            x=self.args.landing_x,
            y=self.args.landing_y,
            z=self.args.landing_z,
            yaw_rad=reference_waypoint.yaw_rad,
        )

    def publish_setpoint_burst(self, pose_msg):
        """Publish several setpoints before requesting OFFBOARD mode.

        PX4 requires a stream of valid setpoints before it allows OFFBOARD mode.
        """
        rate = self.rospy.Rate(self.args.publish_rate)
        for _ in range(self.args.prime_count):
            pose_msg.header.stamp = self.rospy.Time.now()
            self.setpoint_pub.publish(pose_msg)
            rate.sleep()

    def set_offboard_mode(self):
        """Request OFFBOARD mode through MAVROS."""
        result = self.mode_client(base_mode=0, custom_mode="OFFBOARD")
        if not result.mode_sent:
            raise RuntimeError("Failed to send OFFBOARD mode request to PX4.")

    def arm_vehicle(self):
        """Arm the vehicle after OFFBOARD setpoint streaming has started."""
        result = self.arm_client(True)
        if not result.success:
            raise RuntimeError("Failed to arm the vehicle through MAVROS.")

    def wait_for_offboard_and_arm(self):
        """Verify that PX4 really entered OFFBOARD and armed successfully."""
        rate = self.rospy.Rate(5)
        timeout = self.rospy.Time.now() + self.rospy.Duration(8.0)

        while not self.rospy.is_shutdown() and self.rospy.Time.now() < timeout:
            if self.current_state and self.current_state.mode == "OFFBOARD":
                break
            rate.sleep()
        else:
            raise RuntimeError("PX4 did not switch into OFFBOARD mode.")

        if self.args.auto_arm:
            timeout = self.rospy.Time.now() + self.rospy.Duration(8.0)
            while not self.rospy.is_shutdown() and self.rospy.Time.now() < timeout:
                if self.current_state and self.current_state.armed:
                    return
                rate.sleep()
            raise RuntimeError("PX4 did not arm successfully after the arm request.")

    def hold_until_reached(self, waypoint: Waypoint):
        """Publish the target pose until the vehicle stays within tolerance."""
        pose_msg = self.build_pose(waypoint)
        rate = self.rospy.Rate(self.args.publish_rate)
        stable_count = 0
        required_stable_count = max(1, int(self.args.hold_time * self.args.publish_rate))

        while not self.rospy.is_shutdown():
            pose_msg.header.stamp = self.rospy.Time.now()
            self.setpoint_pub.publish(pose_msg)

            if self.current_pose is not None:
                dist = distance_3d(self.current_pose, waypoint)
                if dist <= self.args.acceptance_radius:
                    stable_count += 1
                else:
                    stable_count = 0

                self.rospy.loginfo_throttle(
                    1.0,
                    "Tracking waypoint id=%s segment=%s layer=%s target=(%.2f, %.2f, %.2f) dist=%.2f",
                    waypoint.waypoint_id,
                    waypoint.segment,
                    waypoint.layer,
                    waypoint.x,
                    waypoint.y,
                    waypoint.z,
                    dist,
                )

                if stable_count >= required_stable_count:
                    return

            rate.sleep()

    def fly_segment_with_speed_limit(self, start_waypoint: Waypoint, target_waypoint: Waypoint):
        """Track a segment with an approximate cruise speed.

        Position setpoints do not directly command velocity. To make the route
        easier to debug and more repeatable, we break long moves into shorter
        intermediate setpoints whose spacing is based on the requested speed.
        """
        if self.args.cruise_speed <= 0.0:
            self.hold_until_reached(target_waypoint)
            return

        segment_distance = distance_between_waypoints(start_waypoint, target_waypoint)
        if segment_distance <= self.args.segment_step_min:
            self.hold_until_reached(target_waypoint)
            return

        step_distance = max(
            self.args.segment_step_min,
            self.args.cruise_speed / self.args.publish_rate,
        )
        num_steps = max(1, int(math.ceil(segment_distance / step_distance)))

        self.rospy.loginfo(
            "Segment id=%s distance=%.2f m, cruise_speed=%.2f m/s, intermediate_steps=%s",
            target_waypoint.waypoint_id,
            segment_distance,
            self.args.cruise_speed,
            num_steps,
        )

        for step_index in range(1, num_steps + 1):
            alpha = step_index / num_steps
            intermediate = interpolate_waypoint(start_waypoint, target_waypoint, alpha)
            self.hold_until_reached(intermediate)

    def perform_bridge_takeoff(self, current_waypoint: Waypoint, route_waypoint: Waypoint):
        """Lift off vertically to a safe bridge-scan height before lateral motion."""
        takeoff_target = Waypoint(
            waypoint_id=-2,
            segment="takeoff",
            layer=-1,
            x=current_waypoint.x,
            y=current_waypoint.y,
            z=self.args.takeoff_z,
            yaw_rad=route_waypoint.yaw_rad,
        )
        self.rospy.loginfo(
            "Takeoff phase: climbing vertically from current pose to z=%.2f",
            self.args.takeoff_z,
        )
        self.fly_segment_with_speed_limit(current_waypoint, takeoff_target)
        return takeoff_target

    def perform_bridge_landing(self, current_waypoint: Waypoint):
        """Return to the bridge deck and hold there as a simple landing surrogate."""
        landing_target = self.landing_waypoint(current_waypoint)
        self.rospy.loginfo(
            "Landing phase: returning to bridge deck target=(%.2f, %.2f, %.2f)",
            landing_target.x,
            landing_target.y,
            landing_target.z,
        )
        self.fly_segment_with_speed_limit(current_waypoint, landing_target)
        return landing_target

    def run(self, waypoints):
        """Execute the full offboard-following sequence."""
        if self.current_state is None or not self.current_state.connected:
            raise RuntimeError("PX4 is not connected through MAVROS.")

        if not waypoints:
            raise RuntimeError("No waypoints were provided to the offboard follower.")

        first_pose = self.build_pose(waypoints[0])
        self.rospy.loginfo("Priming setpoints before entering OFFBOARD mode...")
        self.publish_setpoint_burst(first_pose)

        self.rospy.loginfo("Requesting OFFBOARD mode...")
        self.set_offboard_mode()

        if self.args.auto_arm:
            self.rospy.loginfo("Arming vehicle...")
            self.arm_vehicle()

        self.wait_for_offboard_and_arm()

        previous_waypoint = self.current_pose_as_waypoint()
        if self.args.use_bridge_takeoff:
            previous_waypoint = self.perform_bridge_takeoff(previous_waypoint, waypoints[0])

        for waypoint in waypoints:
            self.rospy.loginfo(
                "Flying to waypoint id=%s segment=%s layer=%s",
                waypoint.waypoint_id,
                waypoint.segment,
                waypoint.layer,
            )
            self.fly_segment_with_speed_limit(previous_waypoint, waypoint)
            previous_waypoint = waypoint

        if self.args.land_on_bridge:
            previous_waypoint = self.perform_bridge_landing(previous_waypoint)

        self.rospy.loginfo("Route completed. Holding final pose.")
        final_pose = self.build_pose(previous_waypoint)
        rate = self.rospy.Rate(self.args.publish_rate)
        end_time = self.rospy.Time.now() + self.rospy.Duration(self.args.final_hold_time)
        while not self.rospy.is_shutdown() and self.rospy.Time.now() < end_time:
            final_pose.header.stamp = self.rospy.Time.now()
            self.setpoint_pub.publish(final_pose)
            rate.sleep()


def build_argument_parser():
    """Build CLI arguments for the bridge scan offboard demo."""
    parser = argparse.ArgumentParser(
        description="Follow local bridge scan CSV waypoints using MAVROS offboard control."
    )
    parser.add_argument(
        "--input",
        default="missions/waypoints/bridge_scan_waypoints.csv",
        help="Input waypoint CSV generated by the bridge scan planner.",
    )
    parser.add_argument(
        "--mavros-ns",
        default="/iris_0/mavros",
        help="MAVROS namespace, for example /iris_0/mavros.",
    )
    parser.add_argument(
        "--publish-rate",
        type=float,
        default=20.0,
        help="Setpoint publish rate in Hz.",
    )
    parser.add_argument(
        "--prime-count",
        type=int,
        default=60,
        help="Number of initial setpoints published before OFFBOARD mode request.",
    )
    parser.add_argument(
        "--acceptance-radius",
        type=float,
        default=0.8,
        help="Distance threshold in meters used to mark a waypoint as reached.",
    )
    parser.add_argument(
        "--hold-time",
        type=float,
        default=1.0,
        help="Time in seconds that the UAV must remain inside the acceptance radius.",
    )
    parser.add_argument(
        "--final-hold-time",
        type=float,
        default=3.0,
        help="Extra hold time at the final waypoint after the route is finished.",
    )
    parser.add_argument(
        "--auto-arm",
        action="store_true",
        help="Arm the vehicle automatically after OFFBOARD mode is requested.",
    )
    parser.add_argument(
        "--preview-only",
        action="store_true",
        help="Print parsed waypoints and exit without contacting ROS.",
    )
    parser.add_argument(
        "--use-bridge-takeoff",
        action="store_true",
        help="Climb vertically from the bridge deck to the scan start height before lateral motion.",
    )
    parser.add_argument(
        "--takeoff-z",
        type=float,
        default=13.0,
        help="Takeoff target height in local coordinates for bridge-deck launches.",
    )
    parser.add_argument(
        "--land-on-bridge",
        action="store_true",
        help="Return to a bridge-deck landing point after the scan route finishes.",
    )
    parser.add_argument(
        "--landing-x",
        type=float,
        default=0.0,
        help="Landing x position on the bridge deck.",
    )
    parser.add_argument(
        "--landing-y",
        type=float,
        default=0.0,
        help="Landing y position on the bridge deck.",
    )
    parser.add_argument(
        "--landing-z",
        type=float,
        default=10.5,
        help="Landing z position on the bridge deck.",
    )
    parser.add_argument(
        "--cruise-speed",
        type=float,
        default=1.5,
        help="Approximate cruise speed in m/s by splitting long moves into smaller setpoints.",
    )
    parser.add_argument(
        "--segment-step-min",
        type=float,
        default=0.5,
        help="Minimum distance in meters between intermediate setpoints on a long segment.",
    )
    parser.add_argument(
        "--start-index",
        type=int,
        default=0,
        help="Index of the first waypoint to execute from the CSV route.",
    )
    parser.add_argument(
        "--max-waypoints",
        type=int,
        default=0,
        help="Limit execution to the first N waypoints after start-index. Use 0 for all waypoints.",
    )
    return parser


def print_preview(waypoints):
    """Print a compact waypoint preview for fast sanity checks."""
    print(f"Loaded {len(waypoints)} waypoint(s)")
    for waypoint in waypoints[:5]:
        print(
            "  "
            f"id={waypoint.waypoint_id} segment={waypoint.segment} layer={waypoint.layer} "
            f"x={waypoint.x:.2f} y={waypoint.y:.2f} z={waypoint.z:.2f} yaw={waypoint.yaw_rad:.3f}"
        )
    if len(waypoints) > 5:
        print(f"  ... {len(waypoints) - 5} more waypoint(s)")


def slice_waypoints(waypoints, start_index: int, max_waypoints: int):
    """Select a sub-route for short and repeatable debugging flights."""
    if start_index < 0 or start_index >= len(waypoints):
        raise RuntimeError(
            f"start-index {start_index} is out of range for {len(waypoints)} waypoint(s)."
        )

    selected = waypoints[start_index:]
    if max_waypoints > 0:
        selected = selected[:max_waypoints]

    if not selected:
        raise RuntimeError("Waypoint slicing produced an empty route.")

    return selected


def main():
    parser = build_argument_parser()
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    csv_path = (project_root / args.input).resolve()
    waypoints = read_waypoint_csv(csv_path)

    if not waypoints:
        print(f"No waypoint rows found in {csv_path}", file=sys.stderr)
        return 1

    try:
        waypoints = slice_waypoints(waypoints, args.start_index, args.max_waypoints)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    print_preview(waypoints)
    print(
        f"Route selection: start_index={args.start_index}, "
        f"selected_waypoints={len(waypoints)}"
    )

    if args.preview_only:
        print("Preview-only mode enabled. Offboard control was skipped.")
        return 0

    try:
        follower = OffboardFollower(args)
        follower.run(waypoints)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
