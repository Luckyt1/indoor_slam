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
    # PCL components linked by Point-LIO, FreeDOM and Scan Context.
    libpcl-common1.12
    libpcl-io1.12
    libpcl-filters1.12
    libpcl-registration1.12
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

recover_legacy_rc_apt_sources() {
    case "${APT_CONFIG:-}" in
        /tmp/bxi-postinstall-apt.*/apt.conf) ;;
        *) return 0 ;;
    esac

    local mirror_dir="${APT_CONFIG%/*}"
    local broken_ports='^[[:space:]]*deb(-src)?[[:space:]].*https?://mirrors\.aliyun\.com/ubuntu/-ports(/|[[:space:]]|$)'
    local disabled_ros='^# postinstall disabled non-Aliyun source:[[:space:]]*deb(-src)?[[:space:]].*/ros2/ubuntu(/|[[:space:]]|$)'
    local recover=0
    if grep -rqsE --include='*.list' "$broken_ports|$disabled_ros" "$mirror_dir"; then
        recover=1
    else
        # Old RC can omit ros2.sources entirely. Ask APT to parse both formats,
        # including Enabled: no, without fetching or requiring cached indexes.
        local mirror_sources system_sources
        local source_format='$(IDENTIFIER) $(BASE_URI)'
        local ros_binary_source='^Packages https?://[^/]+/ros2/ubuntu(/|$)'
        if mirror_sources="$(apt-get indextargets --no-release-info --format "$source_format")" \
            && ! grep -qE "$ros_binary_source" <<<"$mirror_sources" \
            && system_sources="$(env -u APT_CONFIG apt-get indextargets \
                --no-release-info --format "$source_format")" \
            && grep -qE "$ros_binary_source" <<<"$system_sources"; then
            recover=1
        fi
    fi
    if [ "$recover" -eq 1 ]; then
        # Old RC only corrupts its temporary sources; the system originals remain valid.
        # Clear the override in this child process, leaving RC and /etc/apt unchanged.
        unset APT_CONFIG
        echo "WARN: broken legacy RC apt mirror detected; using system apt sources for SLAM" >&2
    fi
}

verify_mapping_libraries() (
    # ROS setup scripts probe optional variables; keep their environment local.
    set +u
    source /opt/ros/humble/setup.bash
    source "$ROOT/install/setup.bash"
    set -u

    for executable in point_lio/pointlio_mapping point_lio/freedom_mapping_node \
                      small_gicp_relocalization/scan_context_mapping_node; do
        binary="$ROOT/install/lib/$executable"
        if [ ! -x "$binary" ]; then
            echo "SLAM runtime executable is missing or not executable: $binary" >&2
            exit 1
        fi
        if ! libraries="$(LC_ALL=C ldd "$binary" 2>&1)"; then
            printf 'Cannot inspect SLAM runtime libraries: %s\n%s\n' "$binary" "$libraries" >&2
            exit 1
        fi
        if grep -q 'not found' <<<"$libraries"; then
            echo "SLAM runtime libraries are missing: $binary" >&2
            grep 'not found' <<<"$libraries" >&2
            exit 1
        fi
    done
)

missing=()
for package in "${APT_PACKAGES[@]}"; do
    if ! package_ready "$package"; then
        missing+=("$package")
    fi
done

if [ "${#missing[@]}" -gt 0 ]; then
    recover_legacy_rc_apt_sources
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

verify_mapping_libraries

sync  # Persist dependencies before declaring recovery complete, including boot recovery.
if [ -r "$ROOT/.version" ]; then
    install -d -m 0755 "$(dirname "$STAMP")"
    tr -d '[:space:]' < "$ROOT/.version" > "$STAMP"
    printf '\n' >> "$STAMP"
fi
rm -f "$PENDING_MARKER"
sync
echo "bxi_rc_slam runtime dependencies installed"
