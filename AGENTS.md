# Repository Guidelines

## Project Structure & Module Organization

This repository is a ROS 2 Humble workspace. Packages live under `src/`: `bxi_slam_manager` coordinates runtime modes, `bxi_nav` contains Nav2 launch/configuration and maps, `bxi_nav_interfaces` defines messages and services, `Point-LIO` provides odometry/mapping, and `small_gicp_relocalization` handles relocalization. Livox integration is in `livox_ros_driver2`; avoid incidental edits to its `3rdparty/` tree or `Point-LIO/third_party/`. First-party test sources are excluded from uploads; local tests belong in ignored `src/*/test/` or `src/*/tests/` directories. Operational documentation is under `docs/`; root scripts install, start, and stop the system.

## Build, Test, and Development Commands

Run development commands on Ubuntu 22.04 with ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Use `colcon build --packages-select nav` (or another package name) for focused builds. Start a local stack with `./start.sh` only when the production service is stopped; use `./stop.sh` afterward. `sudo ./install.sh` deploys into `/opt` and is not a routine development command.

## Coding Style & Naming Conventions

Match nearby code. Python uses four spaces, `snake_case` functions/modules, `PascalCase` classes, and type hints. C++ uses two-space continuation/style consistent with ROS 2, `PascalCase` types, and `camelCase` functions. Keep ROS package, topic, parameter, and YAML keys in `snake_case`. `small_gicp_relocalization` retains optional pre-commit lint configuration.

## Testing Guidelines

Run relevant local checks and build the affected production packages. First-party test sources and test-only build dependencies are not distributed in this workspace; keep any local regression scripts in ignored test directories. Report verification commands, results, and any gaps.

## Commit & Pull Request Guidelines

History favors concise, imperative Conventional Commit subjects such as `fix(nav): improve recovery and obstacle safety` and `feat: align SLAM maps and Nav2 navigation`. Keep commits focused. Pull requests should explain behavior and risk, list tested commands/hardware, link issues, and include RViz screenshots or logs when navigation or mapping output changes.

## Deployment Safety

For builds on `192.168.88.162`, use only `/home/bxi/bxi_rc_build_tmp`: clean it before building, remove it afterward, and verify removal. Never modify remote `/opt` unless deployment was explicitly requested.

## Dependency & OTA Ownership

This release owns `scripts/postinstall.sh`. Whenever an apt, pip, or ROS dependency is added, verify whether robots upgraded only through OTA need it at runtime. If they do, add it to this repository's postinstall and contract test; build-only dependencies stay in CI/rosdep. Never rely on `bxi_rc_ros2` or another package to install SLAM dependencies.
