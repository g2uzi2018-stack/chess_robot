#!/usr/bin/env bash
# 从工作区启动当前开发安装；各实体进程由独立的用户服务持有。
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."
# 不继承当前终端的其他 ROS 安装、domain 或视觉源码覆盖。
exec env -i HOME="$HOME" USER="$(id -un)" PATH=/usr/local/bin:/usr/bin:/bin \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}" LANG=C.UTF-8 \
  ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 \
  PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
  /bin/bash -c 'source tools/env.sh || exit
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/install/dev/chess_robot_vision/share/chess_robot_vision/config/large_images_fastdds.xml"
    exec python3 -m chess_robot_tasks.dev_site "$@"' dev-site "$@"
