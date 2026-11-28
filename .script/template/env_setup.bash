#!/bin/bash

# 在 zsh 中误 source 本文件时，转发到 zsh 版本。
# zsh 没有 BASH_SOURCE，ROS 的 setup.bash 会把当前目录误当成安装根，导致环境不生效。
if [ -n "${ZSH_VERSION:-}" ]; then
    source "${HOME}/env_setup.zsh"
    return 0
fi

: "${RMCS_PATH:=/workspaces/RMCS}"

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RCUTILS_COLORIZED_OUTPUT=1

source /opt/ros/jazzy/setup.bash

if [ -f "/rmcs_install/local_setup.bash" ]; then
    source /rmcs_install/local_setup.bash
elif [ -f "${RMCS_PATH}/rmcs_ws/install/local_setup.bash" ]; then
    source "${RMCS_PATH}/rmcs_ws/install/local_setup.bash"
fi

export RMCS_ROBOT_TYPE=""
