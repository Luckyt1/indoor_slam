#!/bin/bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
INSTALL_DIR="${BXI_SLAM_INSTALL_DIR:-/opt/bxi/bxi_rc_slam/install}"
SMALL_GICP_VENDOR_DIR="$ROOT_DIR/src/small_gicp_relocalization/vendor"
SMALL_GICP_VENDOR_ARCHIVE="$SMALL_GICP_VENDOR_DIR/small_gicp-v1.0.1.tar.gz"
SMALL_GICP_VENDOR_SHA256="$SMALL_GICP_VENDOR_ARCHIVE.sha256"

cmake_args=(
    -DCMAKE_BUILD_TYPE=Release
    -DBUILD_TESTING=OFF
)

preflight_small_gicp() {
    if [[ -n "${SMALL_GICP_SOURCE_DIR:-}" ]]; then
        if [[ ! -f "$SMALL_GICP_SOURCE_DIR/CMakeLists.txt" ]]; then
            echo "invalid SMALL_GICP_SOURCE_DIR: $SMALL_GICP_SOURCE_DIR" >&2
            exit 1
        fi
        cmake_args+=("-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$SMALL_GICP_SOURCE_DIR")
        return
    fi

    if [[ ! -f "$SMALL_GICP_VENDOR_ARCHIVE" ]]; then
        echo "missing bundled small_gicp archive: $SMALL_GICP_VENDOR_ARCHIVE" >&2
        exit 1
    fi
    if [[ ! -f "$SMALL_GICP_VENDOR_SHA256" ]]; then
        echo "missing bundled small_gicp checksum: $SMALL_GICP_VENDOR_SHA256" >&2
        exit 1
    fi

    (
        cd "$SMALL_GICP_VENDOR_DIR"
        sha256sum --check "$(basename "$SMALL_GICP_VENDOR_SHA256")"
    )
}

if [ "$(id -u)" -ne 0 ]; then
    echo "install.sh must run as root" >&2
    exit 1
fi

# ROS setup scripts probe optional variables and are not nounset-safe.
set +u
source /opt/ros/humble/setup.bash
if [ -f /opt/bxi/bxi_ros2_pkg/setup.bash ]; then
    source /opt/bxi/bxi_ros2_pkg/setup.bash
fi
set -u

cd "$ROOT_DIR"

# Source archives created on Windows may not retain Unix executable bits.
# Restore them before running the converter contract check below.
chmod 755 "$ROOT_DIR/pcd2pgm_headless" \
          "$ROOT_DIR/start.sh" \
          "$ROOT_DIR/stop.sh" \
          "$ROOT_DIR/install.sh"

# Keep the bundled converter and map-pipeline config on the same operation-ID
# contract. This fails installation immediately instead of failing when the
# user finishes a mapping session (for example, legacy "closing" vs "close").
while IFS='=' read -r key operation; do
    case "$key" in
        pipeline.step.*.operation)
            "$ROOT_DIR/pcd2pgm_headless" \
                --params map "$operation" >/dev/null
            ;;
    esac
done < "$ROOT_DIR/scans_nav2_map.cfg"

preflight_small_gicp

rm -rf build log "$INSTALL_DIR"

colcon build \
    --merge-install \
    --install-base "$INSTALL_DIR" \
    --cmake-args "${cmake_args[@]}"

chmod 755 "$ROOT_DIR/start.sh" "$ROOT_DIR/stop.sh" "$ROOT_DIR/install.sh"
echo "bxi_rc_slam installed at $INSTALL_DIR"
