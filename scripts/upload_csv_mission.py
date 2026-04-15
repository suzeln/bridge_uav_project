#!/usr/bin/env python3

import argparse
import csv
import math
import os
import sys
from pathlib import Path


def read_waypoint_csv(path: Path):
    """Read the intermediate bridge scan waypoint CSV.

    The CSV is intentionally simple so that planning, inspection, and mission
    upload stay decoupled. This script is the bridge between the planner and
    MAVROS mission services.
    """
    with path.open() as handle:
        return list(csv.DictReader(handle))


def build_local_waypoint_message(mavros_msgs, waypoint: dict, is_current: bool):
    """Convert one CSV row into a MAVROS mission waypoint.

    We use a local-frame waypoint so the baseline can stay aligned with the
    Gazebo/PX4 simulation coordinates used during bridge scanning experiments.
    """
    msg = mavros_msgs.msg.Waypoint()
    msg.frame = mavros_msgs.msg.Waypoint.FRAME_LOCAL_NED
    msg.command = mavros_msgs.msg.CommandCode.NAV_WAYPOINT
    msg.is_current = is_current
    msg.autocontinue = True

    # Param1: hold time at waypoint in seconds.
    # Param2: acceptance radius in meters.
    # Param3: pass radius, left as zero for the baseline mission.
    # Param4: desired yaw at the waypoint in degrees.
    msg.param1 = 0.0
    msg.param2 = 1.0
    msg.param3 = 0.0
    msg.param4 = math.degrees(float(waypoint["yaw_rad"]))

    # For local frames, MAVROS still stores the position in x_lat, y_long,
    # z_alt fields. The field names are historical, not geographic here.
    msg.x_lat = float(waypoint["x"])
    msg.y_long = float(waypoint["y"])
    msg.z_alt = float(waypoint["z"])
    return msg


def print_mission_preview(rows):
    """Print a compact preview for quick debugging without ROS."""
    print(f"Mission preview: {len(rows)} waypoint(s)")
    for row in rows[:5]:
        print(
            "  "
            f"id={row['id']} segment={row['segment']} layer={row['layer']} "
            f"x={row['x']} y={row['y']} z={row['z']} yaw_rad={row['yaw_rad']}"
        )
    if len(rows) > 5:
        print(f"  ... {len(rows) - 5} more waypoint(s)")


def import_ros_dependencies():
    """Import ROS Python packages with a helpful error on env mismatches."""
    try:
        import rospy
        import mavros_msgs.msg
        import mavros_msgs.srv
    except ModuleNotFoundError as exc:
        missing_module = exc.name or "a required ROS Python package"
        interpreter = Path(sys.executable).resolve()
        message = [
            f"Missing Python module: {missing_module}",
            f"Current interpreter: {interpreter}",
            "",
            "This usually means the mission uploader is running under a Conda",
            "environment while ROS Noetic packages are installed for the system Python.",
            "",
            "Try one of these options:",
            f"  1. Run with system Python: /usr/bin/python3 {Path(__file__).resolve()} --clear-first",
            "  2. Deactivate Conda, then rerun the same command.",
            "  3. Install the missing ROS Python packages into the active environment.",
        ]
        raise RuntimeError("\n".join(message)) from exc

    return rospy, mavros_msgs


def configure_ros_logging():
    """Keep ROS client logs inside the project so the script is portable."""
    project_root = Path(__file__).resolve().parents[1]
    ros_home = project_root / "logs" / "ros_home"
    ros_log_dir = ros_home / "log"
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("ROS_HOME", str(ros_home))
    os.environ.setdefault("ROS_LOG_DIR", str(ros_log_dir))


def upload_with_mavros(csv_rows, mission_ns: str, clear_first: bool):
    """Upload the CSV-defined mission through MAVROS services."""
    configure_ros_logging()
    rospy, mavros_msgs = import_ros_dependencies()

    push_service_name = f"{mission_ns}/push"
    clear_service_name = f"{mission_ns}/clear"

    if not rospy.core.is_initialized():
        rospy.init_node("bridge_scan_mission_uploader", anonymous=True, disable_signals=True)

    rospy.loginfo("Waiting for MAVROS mission services...")
    try:
        rospy.wait_for_service(push_service_name, timeout=15.0)
        if clear_first:
            rospy.wait_for_service(clear_service_name, timeout=15.0)
    except (rospy.ROSException, rospy.ROSInterruptException, OSError) as exc:
        message = [
            f"Unable to reach MAVROS mission services under namespace {mission_ns}.",
            "Make sure `roscore` is running and MAVROS is connected to PX4/SITL.",
            f"Expected service: {push_service_name}",
        ]
        if clear_first:
            message.append(f"Expected service: {clear_service_name}")
        message.append("")
        message.append(f"Underlying error: {exc}")
        raise RuntimeError("\n".join(message)) from exc

    push_client = rospy.ServiceProxy(push_service_name, mavros_msgs.srv.WaypointPush)
    clear_client = None
    if clear_first:
        clear_client = rospy.ServiceProxy(clear_service_name, mavros_msgs.srv.WaypointClear)

    if clear_client is not None:
        clear_result = clear_client()
        rospy.loginfo("Mission clear result: success=%s", clear_result.success)

    waypoints = []
    for index, row in enumerate(csv_rows):
        waypoints.append(
            build_local_waypoint_message(
                mavros_msgs,
                row,
                is_current=(index == 0),
            )
        )

    result = push_client(start_index=0, waypoints=waypoints)
    rospy.loginfo(
        "Mission upload result: success=%s, transferred=%s",
        result.success,
        result.wp_transfered,
    )
    return result.success


def main():
    parser = argparse.ArgumentParser(
        description="Upload bridge scan CSV waypoints to PX4 through MAVROS mission services."
    )
    parser.add_argument(
        "--input",
        default="missions/waypoints/bridge_scan_waypoints.csv",
        help="Input waypoint CSV generated by the planner.",
    )
    parser.add_argument(
        "--mission-ns",
        default="/iris_0/mavros/mission",
        help="MAVROS mission namespace, e.g. /iris_0/mavros/mission or /mavros/mission.",
    )
    parser.add_argument(
        "--clear-first",
        action="store_true",
        help="Clear the previous mission before pushing the new one.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Parse and preview the mission without contacting ROS or MAVROS.",
    )
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    csv_path = (project_root / args.input).resolve()
    rows = read_waypoint_csv(csv_path)

    if not rows:
        print(f"No waypoint rows found in {csv_path}", file=sys.stderr)
        return 1

    print_mission_preview(rows)

    if args.dry_run:
        print("Dry-run mode enabled. MAVROS upload was skipped.")
        return 0

    try:
        success = upload_with_mavros(rows, mission_ns=args.mission_ns, clear_first=args.clear_first)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    return 0 if success else 2


if __name__ == "__main__":
    raise SystemExit(main())
