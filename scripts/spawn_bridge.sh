#!/usr/bin/env bash

set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODEL_NAME="${MODEL_NAME:-bridge_model}"
MODEL_FILE="${MODEL_FILE:-$PROJECT_ROOT/models/bridge_model/model.sdf}"
POSE_X="${POSE_X:-0}"
POSE_Y="${POSE_Y:-0}"
POSE_Z="${POSE_Z:-9}"
POSE_R="${POSE_R:-0}"
POSE_P="${POSE_P:-0}"
POSE_YAW="${POSE_YAW:-0}"

if [[ ! -f "$MODEL_FILE" ]]; then
  echo "Bridge model not found: $MODEL_FILE"
  exit 1
fi

echo "Spawn helper for Gazebo Classic bridge model"
echo "Model: $MODEL_NAME"
echo "File: $MODEL_FILE"
echo "Pose: $POSE_X $POSE_Y $POSE_Z $POSE_R $POSE_P $POSE_YAW"
echo
echo "Use this after gazebo is running:"
echo "rosrun gazebo_ros spawn_model -file \"$MODEL_FILE\" -sdf -model \"$MODEL_NAME\" -x $POSE_X -y $POSE_Y -z $POSE_Z -R $POSE_R -P $POSE_P -Y $POSE_YAW"
