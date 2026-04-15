#!/usr/bin/env python3

import argparse
import csv
import json
from pathlib import Path


def read_xyz_points(path: Path):
    points = []
    with path.open() as handle:
        reader = csv.reader(handle)
        for row in reader:
            if len(row) < 3:
                continue
            try:
                points.append((float(row[0]), float(row[1]), float(row[2])))
            except ValueError:
                continue
    return points


def voxel_index(point, origin, voxel_size):
    return (
        int((point[0] - origin[0]) // voxel_size),
        int((point[1] - origin[1]) // voxel_size),
        int((point[2] - origin[2]) // voxel_size),
    )


def point_in_roi(point, roi):
    return (
        roi["x_min"] <= point[0] <= roi["x_max"]
        and roi["y_min"] <= point[1] <= roi["y_max"]
        and roi["z_min"] <= point[2] <= roi["z_max"]
    )


def main():
    parser = argparse.ArgumentParser(description="Evaluate bridge reconstruction coverage from XYZ points.")
    parser.add_argument("--points", required=True, help="CSV or XYZ text file with x,y,z per line.")
    parser.add_argument("--report", default="logs/coverage_report.json", help="Output JSON report path.")
    parser.add_argument("--voxel-size", type=float, default=1.0, help="Voxel size in meters.")
    parser.add_argument("--min-points", type=int, default=3, help="Minimum points to mark a voxel covered.")
    parser.add_argument("--x-min", type=float, required=True)
    parser.add_argument("--x-max", type=float, required=True)
    parser.add_argument("--y-min", type=float, required=True)
    parser.add_argument("--y-max", type=float, required=True)
    parser.add_argument("--z-min", type=float, required=True)
    parser.add_argument("--z-max", type=float, required=True)
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parents[1]
    points_path = Path(args.points).expanduser().resolve()
    report_path = (project_root / args.report).resolve()
    report_path.parent.mkdir(parents=True, exist_ok=True)

    roi = {
        "x_min": args.x_min,
        "x_max": args.x_max,
        "y_min": args.y_min,
        "y_max": args.y_max,
        "z_min": args.z_min,
        "z_max": args.z_max,
    }

    all_points = read_xyz_points(points_path)
    roi_points = [point for point in all_points if point_in_roi(point, roi)]

    origin = (roi["x_min"], roi["y_min"], roi["z_min"])
    voxel_counts = {}
    for point in roi_points:
        idx = voxel_index(point, origin, args.voxel_size)
        voxel_counts[idx] = voxel_counts.get(idx, 0) + 1

    x_bins = max(1, int((roi["x_max"] - roi["x_min"]) / args.voxel_size))
    y_bins = max(1, int((roi["y_max"] - roi["y_min"]) / args.voxel_size))
    z_bins = max(1, int((roi["z_max"] - roi["z_min"]) / args.voxel_size))
    total_voxels = x_bins * y_bins * z_bins
    covered_voxels = sum(1 for count in voxel_counts.values() if count >= args.min_points)
    sparse_voxels = [idx for idx, count in voxel_counts.items() if count < args.min_points]

    report = {
        "points_file": str(points_path),
        "roi": roi,
        "voxel_size": args.voxel_size,
        "min_points": args.min_points,
        "total_input_points": len(all_points),
        "roi_points": len(roi_points),
        "total_voxels": total_voxels,
        "observed_voxels": len(voxel_counts),
        "covered_voxels": covered_voxels,
        "coverage_ratio": covered_voxels / total_voxels if total_voxels else 0.0,
        "sparse_voxel_count": len(sparse_voxels),
        "sparse_voxel_examples": sparse_voxels[:20],
    }

    report_path.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
