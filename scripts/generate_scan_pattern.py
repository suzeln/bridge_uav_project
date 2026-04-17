#!/usr/bin/env python3

import argparse
import csv
import json
import math
from pathlib import Path


def parse_simple_yaml(path: Path) -> dict:
    """Parse the small project config without external dependencies.

    The config format is intentionally simple so that the script can run in a
    fresh ROS/PX4 environment without requiring PyYAML.
    """
    data = {}
    stack = [(0, data)]

    for raw_line in path.read_text().splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip():
            continue

        indent = len(line) - len(line.lstrip(" "))
        key, value = [part.strip() for part in line.strip().split(":", 1)]

        # Move back to the correct parent block when indentation decreases.
        while stack and indent < stack[-1][0]:
            stack.pop()

        current = stack[-1][1]
        if value == "":
            current[key] = {}
            stack.append((indent + 2, current[key]))
        else:
            current[key] = parse_scalar(value)

    return data


def parse_scalar(value: str):
    """Convert a config value into bool, int, float, or keep it as text."""
    lowered = value.lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    try:
        if "." in value:
            return float(value)
        return int(value)
    except ValueError:
        return value


def frange(start: float, stop: float, step: float):
    """Return evenly spaced values including the end when possible."""
    values = []
    current = start
    while current <= stop + 1e-9:
        values.append(round(current, 6))
        current += step
    return values


def yaw_to_face_bridge(track_y: float, center_y: float) -> float:
    """Make the vehicle yaw toward the bridge center line.

    In the baseline setup, the bridge spans the x axis and the scan tracks are
    placed on the positive and negative y sides of the bridge.
    """
    return -math.pi / 2.0 if track_y > center_y else math.pi / 2.0


def build_vertical_layers(scan: dict, default_z_min: float, default_z_max: float):
    """Build the scan heights used for bridge-side inspection.

    The original baseline derived heights from the full bridge bounding box,
    which made some waypoints too high for stable bridge-surface mapping. The
    updated logic lets the config clamp side-scan heights explicitly so the UAV
    stays close to the bridge body and keeps seeing useful structure.
    """
    z_min = scan.get("side_z_min", default_z_min)
    z_max = scan.get("side_z_max", default_z_max)

    if scan["layer_count"] == 1:
        return [round((z_min + z_max) / 2.0, 6)]

    z_step = (z_max - z_min) / (scan["layer_count"] - 1)
    return [round(z_min + idx * z_step, 6) for idx in range(scan["layer_count"])]


def side_track_y(bridge: dict, scan: dict, side: str):
    """Compute a track that hugs the bridge side instead of flying far away."""
    bridge_half_width = bridge["width"] / 2.0
    side_clearance = scan.get("side_clearance_y", scan.get("offset_y", 0.0))
    if side == "left":
        return round(bridge["center_y"] + bridge_half_width + side_clearance, 6)
    return round(bridge["center_y"] - bridge_half_width - side_clearance, 6)


def bridge_edge_y(bridge: dict, side: str, inset: float):
    """Return a point near the bridge deck edge for the chosen side."""
    half_width = bridge["width"] / 2.0
    if side == "left":
        return round(bridge["center_y"] + half_width - inset, 6)
    return round(bridge["center_y"] - half_width + inset, 6)


def frange_from_zero(stop: float, step: float):
    """Build a monotonic sequence starting from zero toward the target."""
    values = [0.0]
    current = 0.0
    if stop < 0.0:
        while current - step >= stop - 1e-9:
            current -= step
            values.append(round(current, 6))
    else:
        while current + step <= stop + 1e-9:
            current += step
            values.append(round(current, 6))
    return values


def make_waypoint(wp_id: int, segment: str, layer: int, x: float, y: float, z: float, yaw_rad: float):
    """Create a single CSV waypoint record."""
    return {
        "id": wp_id,
        "segment": segment,
        "layer": layer,
        "x": round(x, 6),
        "y": round(y, 6),
        "z": round(z, 6),
        "yaw_rad": round(yaw_rad, 6),
    }


def build_left_side_bridge_profile(bridge: dict, scan: dict, x_min: float, x_max: float):
    """Generate a dedicated left-side bridge scan profile.

    The route first approaches the left deck edge, then moves outside the rail,
    descends below deck level to observe the bridge side, performs a lower side
    scan, and finally climbs back toward the deck before the separate landing
    logic returns the UAV to the bridge deck.
    """
    side_y = side_track_y(bridge, scan, "left")
    deck_edge_y = bridge_edge_y(bridge, "left", scan.get("deck_edge_inset_y", 0.8))
    yaw = yaw_to_face_bridge(side_y, bridge["center_y"])

    approach_z = scan.get("approach_z", 0.8)
    side_scan_z_lower = scan.get("side_scan_z_lower", -1.4)
    side_scan_z_upper = scan.get("side_scan_z_upper", -0.4)
    exit_z = scan.get("exit_z", 0.6)
    x_step = scan["waypoint_spacing_x"]

    center_to_east = frange_from_zero(x_max, x_step)
    east_to_west = [round(x, 6) for x in reversed(frange(x_min, x_max - x_step, x_step))]

    waypoints = []
    wp_id = 0

    # Approach from the bridge deck toward the left edge.
    for segment, x, y, z in [
        ("left_edge_approach", 0.0, deck_edge_y, approach_z),
        ("left_outer_approach", 0.0, side_y, approach_z),
        ("left_descend", 0.0, side_y, side_scan_z_lower),
    ]:
        waypoints.append(make_waypoint(wp_id, segment, 0, x, y, z, yaw))
        wp_id += 1

    # First scan pass: move from bridge center toward the eastern end at a low
    # height so the lidar sees the bridge side instead of only the deck.
    for x in center_to_east[1:]:
        waypoints.append(make_waypoint(wp_id, "left_side_lower", 0, x, side_y, side_scan_z_lower, yaw))
        wp_id += 1

    # Second pass: move back across the side at a slightly higher level to pick
    # up rails and the upper side structure while still avoiding the bridge top.
    for x in [x_max] + east_to_west:
        waypoints.append(make_waypoint(wp_id, "left_side_upper", 1, x, side_y, side_scan_z_upper, yaw))
        wp_id += 1

    # Climb back toward the bridge edge so the deck landing logic starts from a
    # more stable point near the side instead of from below the deck.
    for segment, x, y, z in [
        ("left_exit_climb", x_min, side_y, exit_z),
        ("left_exit_edge", x_min, deck_edge_y, exit_z),
    ]:
        waypoints.append(make_waypoint(wp_id, segment, 2, x, y, z, yaw))
        wp_id += 1

    return waypoints


def build_track(side_name: str, track_y: float, z_values: list, x_values: list, center_y: float):
    """Generate one serpentine scan track for a bridge side.

    Each height layer flips the x traversal direction. This reduces dead time
    caused by large turnarounds at the end of each layer.
    """
    waypoints = []
    wp_id = 0
    for layer_idx, z in enumerate(z_values):
        ordered_x = x_values if layer_idx % 2 == 0 else list(reversed(x_values))
        yaw = yaw_to_face_bridge(track_y, center_y)
        for x in ordered_x:
            waypoints.append(
                {
                    "id": wp_id,
                    "segment": side_name,
                    "layer": layer_idx,
                    "x": x,
                    "y": track_y,
                    "z": z,
                    "yaw_rad": round(yaw, 6),
                }
            )
            wp_id += 1
    return waypoints


def main():
    parser = argparse.ArgumentParser(description="Generate baseline bridge scan waypoints.")
    parser.add_argument(
        "--config",
        default="missions/scan_patterns/bridge_scan_config.yaml",
        help="Path to the scan config file.",
    )
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    config_path = (project_root / args.config).resolve()
    config = parse_simple_yaml(config_path)

    bridge = config["bridge"]
    scan = config["scan"]
    output = config["output"]

    # Expand the bridge bounding box with entry/exit margins so the UAV starts
    # observing slightly before the bridge and continues slightly after it.
    x_min = bridge["center_x"] - bridge["length"] / 2.0 - scan["entry_margin_x"]
    x_max = bridge["center_x"] + bridge["length"] / 2.0 + scan["exit_margin_x"]
    default_z_min = bridge["center_z"] - bridge["height"] / 2.0 + scan["lower_margin_z"]
    default_z_max = bridge["center_z"] + bridge["height"] / 2.0 + scan["upper_margin_z"]
    z_values = build_vertical_layers(scan, default_z_min, default_z_max)

    x_values = frange(x_min, x_max, scan["waypoint_spacing_x"])
    all_waypoints = []
    scan_mode = scan.get("scan_mode", "both_sides")

    if scan_mode == "left_side_bridge_profile":
        all_waypoints.extend(build_left_side_bridge_profile(bridge, scan, x_min, x_max))

    # Generate bridge-hugging side scans. The left-side-only mode is still kept
    # as a simpler baseline for comparison against the dedicated profile route.
    elif scan["include_left_side"] and scan_mode in ("left_side_only", "both_sides"):
        all_waypoints.extend(
            build_track(
                "left_side",
                side_track_y(bridge, scan, "left"),
                z_values,
                x_values,
                bridge["center_y"],
            )
        )

    if scan["include_right_side"] and scan_mode == "both_sides":
        right_track = build_track(
            "right_side",
            side_track_y(bridge, scan, "right"),
            z_values,
            x_values,
            bridge["center_y"],
        )
        base_id = len(all_waypoints)
        for idx, waypoint in enumerate(right_track):
            waypoint["id"] = base_id + idx
        all_waypoints.extend(right_track)

    csv_path = project_root / output["waypoint_csv"]
    json_path = project_root / output["metadata_json"]
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    # Save a simple CSV first. This intermediate format is easy to visualize,
    # debug, and convert into MAVROS or QGroundControl mission files later.
    with csv_path.open("w", newline="") as csv_file:
        writer = csv.DictWriter(
            csv_file,
            fieldnames=["id", "segment", "layer", "x", "y", "z", "yaw_rad"],
        )
        writer.writeheader()
        writer.writerows(all_waypoints)

    # Save generation metadata so experiments remain reproducible.
    metadata = {
        "config": str(config_path),
        "bridge": bridge,
        "scan": scan,
        "waypoint_count": len(all_waypoints),
        "segments": sorted({waypoint["segment"] for waypoint in all_waypoints}),
        "z_values": z_values,
        "x_range": [x_min, x_max],
        "track_y": {
            "left": side_track_y(bridge, scan, "left") if scan["include_left_side"] else None,
            "right": side_track_y(bridge, scan, "right") if scan["include_right_side"] else None,
        },
        "scan_mode": scan_mode,
    }
    json_path.write_text(json.dumps(metadata, indent=2))

    print(f"Wrote {len(all_waypoints)} waypoints to {csv_path}")
    print(f"Wrote metadata to {json_path}")


if __name__ == "__main__":
    main()
