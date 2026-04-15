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
    return math.pi if track_y > center_y else 0.0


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
    z_min = bridge["center_z"] - bridge["height"] / 2.0 + scan["lower_margin_z"]
    z_max = bridge["center_z"] + bridge["height"] / 2.0 + scan["upper_margin_z"]

    # Build the vertical scan layers. A single layer uses the center height.
    if scan["layer_count"] == 1:
        z_values = [round((z_min + z_max) / 2.0, 6)]
    else:
        z_step = (z_max - z_min) / (scan["layer_count"] - 1)
        z_values = [round(z_min + idx * z_step, 6) for idx in range(scan["layer_count"])]

    x_values = frange(x_min, x_max, scan["waypoint_spacing_x"])
    all_waypoints = []

    # Generate the left-side and right-side scans independently so later we can
    # attach different yaw, speed, or sensor policies to each segment.
    if scan["include_left_side"]:
        all_waypoints.extend(
            build_track(
                "left_side",
                bridge["center_y"] + scan["offset_y"],
                z_values,
                x_values,
                bridge["center_y"],
            )
        )

    if scan["include_right_side"]:
        right_track = build_track(
            "right_side",
            bridge["center_y"] - scan["offset_y"],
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
    }
    json_path.write_text(json.dumps(metadata, indent=2))

    print(f"Wrote {len(all_waypoints)} waypoints to {csv_path}")
    print(f"Wrote metadata to {json_path}")


if __name__ == "__main__":
    main()
