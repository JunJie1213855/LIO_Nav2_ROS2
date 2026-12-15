#!/usr/bin/env bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(dirname -- "$SCRIPT_DIR")"
cd "$WORKSPACE_ROOT" || exit 1

# 目录迁移后首次运行：./scripts/build.sh --cmake-clean-cache
# 可用 MAKEFLAGS="-j2" 限制单包编译并行度，其余参数透传给 colcon。
MAKEFLAGS="${MAKEFLAGS:--j12}" colcon build --executor sequential "$@" \
                --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
