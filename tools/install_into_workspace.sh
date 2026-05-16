#!/usr/bin/env bash
set -euo pipefail

ADAPTER_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE="${1:-$HOME/workspace}"
SUPER_DIR="${2:-$WORKSPACE/src/SUPER_upstream}"
TARGET_PKG_DIR="$WORKSPACE/src/super_mrs_bridge"

if [[ ! -d "$WORKSPACE/src" ]]; then
  echo "workspace/src 不存在: $WORKSPACE/src" >&2
  exit 1
fi

if [[ ! -d "$SUPER_DIR/.git" ]]; then
  echo "官方 SUPER 仓库不存在或不是 git 仓库: $SUPER_DIR" >&2
  echo "请先把 https://github.com/hku-mars/SUPER 克隆到 $SUPER_DIR" >&2
  exit 1
fi

mkdir -p "$TARGET_PKG_DIR"

if [[ "$(readlink -f "$ADAPTER_DIR")" != "$(readlink -f "$TARGET_PKG_DIR")" ]]; then
  if command -v rsync >/dev/null 2>&1; then
    rsync -a \
      --delete \
      --exclude '.git' \
      --exclude '__pycache__' \
      --exclude '.pytest_cache' \
      "$ADAPTER_DIR"/ "$TARGET_PKG_DIR"/
  else
    cp -a "$ADAPTER_DIR"/. "$TARGET_PKG_DIR"/
    find "$TARGET_PKG_DIR" -type d \( -name __pycache__ -o -name .pytest_cache \) -prune -exec rm -rf {} +
  fi
fi

PATCH_FILE="$TARGET_PKG_DIR/patches/super_upstream_compat.patch"
if git -C "$SUPER_DIR" apply --check "$PATCH_FILE" >/dev/null 2>&1; then
  git -C "$SUPER_DIR" apply "$PATCH_FILE"
  echo "已应用 SUPER 上游兼容补丁。"
elif git -C "$SUPER_DIR" apply -R --check "$PATCH_FILE" >/dev/null 2>&1; then
  echo "SUPER 上游兼容补丁已存在，跳过。"
else
  echo "无法自动应用补丁: $PATCH_FILE" >&2
  echo "请检查 $SUPER_DIR 是否已被手工改动。" >&2
  exit 1
fi

MRS_CFG_DIR="$WORKSPACE/mrs_octomap_freecam"
MODEL_DIR="$WORKSPACE/src/mrs_uav_custom_models"

mkdir -p "$MRS_CFG_DIR/config"
mkdir -p "$MODEL_DIR/models/mrs_robots_description/sdf"
mkdir -p "$MODEL_DIR/ROMFS/px4fmu_common/init.d-posix/airframes"

cp "$TARGET_PKG_DIR/integration/mrs_octomap_freecam/map_super_mid360.launch" "$MRS_CFG_DIR/"
cp "$TARGET_PKG_DIR/integration/mrs_octomap_freecam/rviz.rviz" "$MRS_CFG_DIR/"
cp "$TARGET_PKG_DIR/integration/mrs_octomap_freecam/session_highspeed.yml" "$MRS_CFG_DIR/"
cp "$TARGET_PKG_DIR"/integration/mrs_octomap_freecam/config/* "$MRS_CFG_DIR/config/"
cp "$TARGET_PKG_DIR/integration/mrs_uav_custom_models/models/mrs_robots_description/sdf/f330_agile.sdf.jinja" \
  "$MODEL_DIR/models/mrs_robots_description/sdf/"
cp "$TARGET_PKG_DIR/integration/mrs_uav_custom_models/ROMFS/px4fmu_common/init.d-posix/airframes/4001_f330_agile" \
  "$MODEL_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/"

SESSION_FILE="$MRS_CFG_DIR/session_highspeed.yml"
SPAWNER_CFG="$MRS_CFG_DIR/config/spawner_udp_mavlink.yaml"

sed -i "s#/home/gzh/workspace#$WORKSPACE#g" "$SESSION_FILE" "$SPAWNER_CFG"
sed -i "s#\\$HOME/workspace#$WORKSPACE#g" "$SESSION_FILE"

echo "安装完成。"
echo "下一步建议："
echo "  1) source /opt/ros/noetic/setup.bash"
echo "  2) cd $WORKSPACE"
echo "  3) catkin build super_mrs_bridge super_planner rog_map mission_planner"
echo "  4) tmuxinator start -p $SESSION_FILE"
