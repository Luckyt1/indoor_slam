#!/usr/bin/env bash
set -euo pipefail

PENDING_MARKER=/var/lib/bxi_ota/postinstall.pending.bxi_rc_slam
ROOT=${BXI_SLAM_ROOT:-/opt/bxi/bxi_rc_slam}
STAMP=/var/lib/bxi_ota/bxi_rc_slam.postinstall.version
LOCK_TIMEOUT_SEC=180

APT_PACKAGES=(
    ros-humble-nav2-msgs
    ros-humble-nav2-bringup
    ros-humble-nav2-core
    ros-humble-nav2-controller
    ros-humble-nav-2d-utils
    ros-humble-nav2-collision-monitor
    ros-humble-nav2-rotation-shim-controller
    ros-humble-tf2
    ros-humble-tf2-msgs
    ros-humble-tf2-ros
    ros-humble-std-msgs
    ros-humble-pluginlib
    ros-humble-pointcloud-to-laserscan
    ros-humble-rcl-interfaces
    ros-humble-sensor-msgs-py
    python3-numpy
    libopencv-core4.5d
    libopencv-imgproc4.5d
    libopencv-imgcodecs4.5d
    libopencv-photo4.5d
)

if [ "$(id -u)" -ne 0 ]; then
    echo "bxi_rc_slam postinstall must run as root" >&2
    exit 1
fi

package_ready() {
    [ "$(dpkg-query -W -f='${db:Status-Status}' "$1" 2>/dev/null)" = installed ] || return 1
    case "$1" in
        ros-humble-tf2|ros-humble-tf2-msgs|ros-humble-tf2-ros)
            # Humble 0.25.24 fixes the waitForTransform / transform-request ABBA deadlock.
            dpkg --compare-versions "$(dpkg-query -W -f='${Version}' "$1")" ge 0.25.24
            ;;
        *) return 0 ;;
    esac
}

missing=()
for package in "${APT_PACKAGES[@]}"; do
    if ! package_ready "$package"; then
        missing+=("$package")
    fi
done

if [ "${#missing[@]}" -gt 0 ]; then
    export DEBIAN_FRONTEND=noninteractive
    apt-get -o "DPkg::Lock::Timeout=${LOCK_TIMEOUT_SEC}" update \
        || echo "WARN: apt update failed; trying cached indexes" >&2
    apt-get -o "DPkg::Lock::Timeout=${LOCK_TIMEOUT_SEC}" install -y \
        --no-install-recommends "${missing[@]}"
fi

for package in "${APT_PACKAGES[@]}"; do
    if ! package_ready "$package"; then
        echo "Runtime dependency is missing or too old: $package (TF2 requires >= 0.25.24)" >&2
        exit 1
    fi
done

sync  # Persist dependencies before declaring recovery complete, including boot recovery.
if [ -r "$ROOT/.version" ]; then
    install -d -m 0755 "$(dirname "$STAMP")"
    tr -d '[:space:]' < "$ROOT/.version" > "$STAMP"
    printf '\n' >> "$STAMP"
fi
rm -f "$PENDING_MARKER"
sync
echo "bxi_rc_slam runtime dependencies installed"
