#!/usr/bin/env python3
"""面向 App 对接的 ROS 2 建图控制节点。

该节点投影 FreeDOM 发布的完整静态点云，生成 Nav2 风格的 2D 栅格地图。
App 通过 ROS 2 action/service/topic 控制建图：开始、暂停/继续、取消、保存、查询状态。
"""

from __future__ import annotations

import argparse
import array
import json
import math
import os
import re
import shutil
import threading
import time
import zlib
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np


# 地图名会直接用于生成文件名，只允许安全字符，避免路径穿越和奇怪文件名。
MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


def indoor_slam_root() -> Path:
    return Path(
        os.environ.get("BXI_INDOOR_SLAM_ROOT", "/opt/bxi/bxi_rc_slam")
    ).expanduser()


def indoor_slam_path(*parts: str) -> Path:
    return indoor_slam_root().joinpath(*parts)


def sanitize_map_name(map_name: str) -> str:
    # 清理并校验地图名，确保后续可以安全拼成 .pgm/.yaml 文件路径。
    cleaned = map_name.strip()
    if not MAP_NAME_RE.fullmatch(cleaned):
        raise ValueError("map_name must be 1-64 chars: A-Z, a-z, 0-9, _ or -")
    return cleaned


def read_binary_pcd_xyz(path: Path) -> np.ndarray:
    """Read the XYZ fields of the frozen binary PCD without changing its bytes."""
    content = path.read_bytes()
    match = re.search(br"(?m)^DATA[ \t]+binary\r?\n", content)
    if match is None:
        raise ValueError("only binary PCD files are supported")
    header = content[:match.end()]
    values: dict[str, list[str]] = {}
    for raw_line in header.decode("ascii").splitlines():
        parts = raw_line.split()
        if parts and not parts[0].startswith("#"):
            values[parts[0].upper()] = parts[1:]

    fields = values.get("FIELDS", [])
    sizes = [int(value) for value in values.get("SIZE", [])]
    types = values.get("TYPE", [])
    counts = [int(value) for value in values.get("COUNT", ["1"] * len(fields))]
    if not fields or not (len(fields) == len(sizes) == len(types) == len(counts)):
        raise ValueError("PCD field metadata is invalid")
    point_count = int(values.get("POINTS", values.get("WIDTH", ["0"]))[0])
    point_step = sum(size * count for size, count in zip(sizes, counts))
    payload = content[match.end():]
    if point_count < 0 or point_step <= 0 or len(payload) != point_count * point_step:
        raise ValueError("PCD binary payload size does not match its header")

    xyz_columns = []
    offset = 0
    for axis in ("x", "y", "z"):
        try:
            index = fields.index(axis)
        except ValueError as exc:
            raise ValueError(f"PCD is missing {axis} field") from exc
        offset = sum(sizes[i] * counts[i] for i in range(index))
        if sizes[index] != 4 or types[index].upper() != "F" or counts[index] != 1:
            raise ValueError(f"PCD {axis} field must be one float32")
        if point_count == 0:
            xyz_columns.append(np.empty(0, dtype=np.float32))
            continue
        xyz_columns.append(np.ndarray(
            shape=(point_count,), dtype="<f4", buffer=payload,
            offset=offset, strides=(point_step,),
        ).copy())
    return np.column_stack(xyz_columns)


def quaternion_to_yaw(
    quaternion: tuple[float, float, float, float],
) -> float:
    """Return planar yaw from a ROS quaternion."""
    qx, qy, qz, qw = quaternion
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("pose quaternion is invalid")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def unique_grid_cells(ix: np.ndarray, iy: np.ndarray, grid_width: int) -> np.ndarray:
    """Return unique flattened grid indices without sorting dense point sets.

    LiDAR frames usually occupy a compact local bounding box. Remapping that box
    lets ``bincount`` deduplicate in O(n) while avoiding an allocation sized to
    the whole (potentially multi-million-cell) map. Sparse/wide inputs retain
    ``np.unique`` as the bounded-memory fallback.
    """
    if ix.size == 0:
        return np.empty(0, dtype=np.int64)
    if ix.size == 1:
        return (iy.astype(np.int64, copy=False) * grid_width
                + ix.astype(np.int64, copy=False))

    min_x = int(np.min(ix))
    max_x = int(np.max(ix))
    min_y = int(np.min(iy))
    max_y = int(np.max(iy))
    local_width = max_x - min_x + 1
    local_height = max_y - min_y + 1
    local_cells = local_width * local_height

    # Dense local boxes benefit from bincount. Cap temporary memory to roughly
    # 8 MiB (one million int64 counters); sparse scans stay on np.unique.
    if local_cells <= max(ix.size * 12, 4096) and local_cells <= 1_000_000:
        local_indices = ((iy - min_y) * local_width + (ix - min_x)).astype(
            np.int64, copy=False
        )
        present = np.flatnonzero(np.bincount(local_indices, minlength=local_cells))
        local_y, local_x = np.divmod(present, local_width)
        return (local_y + min_y) * grid_width + (local_x + min_x)

    return np.unique(iy * grid_width + ix)


def best_effort_ros_cleanup(executor: Any, node: Any, ros: Any) -> None:
    """Tear down ROS objects without allowing a repeated SIGINT to escape."""
    try:
        executor.shutdown()
    except (Exception, KeyboardInterrupt):
        pass
    try:
        node.destroy_node()
    except (Exception, KeyboardInterrupt):
        pass
    try:
        if ros.ok():
            ros.shutdown()
    except (Exception, KeyboardInterrupt):
        pass


def _binary_dilate(mask: np.ndarray) -> np.ndarray:
    expanded = mask.copy()
    expanded[1:, :] |= mask[:-1, :]
    expanded[:-1, :] |= mask[1:, :]
    expanded[:, 1:] |= mask[:, :-1]
    expanded[:, :-1] |= mask[:, 1:]
    expanded[1:, 1:] |= mask[:-1, :-1]
    expanded[1:, :-1] |= mask[:-1, 1:]
    expanded[:-1, 1:] |= mask[1:, :-1]
    expanded[:-1, :-1] |= mask[1:, 1:]
    return expanded


def _binary_erode(mask: np.ndarray) -> np.ndarray:
    eroded = mask.copy()
    eroded[1:, :] &= mask[:-1, :]
    eroded[:-1, :] &= mask[1:, :]
    eroded[:, 1:] &= mask[:, :-1]
    eroded[:, :-1] &= mask[:, 1:]
    eroded[1:, 1:] &= mask[:-1, :-1]
    eroded[1:, :-1] &= mask[:-1, 1:]
    eroded[:-1, 1:] &= mask[1:, :-1]
    eroded[:-1, :-1] &= mask[1:, 1:]
    return eroded


def clean_occupied_mask(
    occupied: np.ndarray,
    *,
    closing_iterations: int,
    min_neighbors: int,
) -> np.ndarray:
    """Close one-cell wall seams and remove unsupported occupied speckles."""
    cleaned = np.asarray(occupied, dtype=bool).copy()

    def remove_speckles(mask: np.ndarray) -> np.ndarray:
        if min_neighbors <= 0 or not np.any(mask):
            return mask
        neighbors = np.zeros(mask.shape, dtype=np.uint8)
        neighbors[1:, :] += mask[:-1, :]
        neighbors[:-1, :] += mask[1:, :]
        neighbors[:, 1:] += mask[:, :-1]
        neighbors[:, :-1] += mask[:, 1:]
        neighbors[1:, 1:] += mask[:-1, :-1]
        neighbors[1:, :-1] += mask[:-1, 1:]
        neighbors[:-1, 1:] += mask[1:, :-1]
        neighbors[:-1, :-1] += mask[1:, 1:]
        return mask & (neighbors >= min_neighbors)

    cleaned = remove_speckles(cleaned)
    for _ in range(max(0, closing_iterations)):
        cleaned = _binary_erode(_binary_dilate(cleaned))
    return remove_speckles(cleaned)


@dataclass
class MappingConfig:
    """建图输出和点云投影参数。"""

    # 保存 .pgm 和 .yaml 的目录。
    output_dir: Path = field(
        default_factory=lambda: indoor_slam_path("data", "maps")
    )
    # 栅格分辨率，单位 m/cell。
    resolution: float = 0.05
    # 输出地图的物理宽度和高度，单位 m。
    size_x: float = 100.0
    size_y: float = 100.0
    # 输出地图左下角在 Point-LIO 世界坐标中的位置。
    origin_x: float = -50.0
    origin_y: float = -50.0
    # 有可信地面时，先把局部地面归一到 ground_reference_z，再应用高度带。
    # 默认障碍带对应离地 0.5~1.6 m；无地面证据处保持原绝对高度规则。
    occupied_z_min: float = -0.8
    occupied_z_max: float = 0.3
    # 落在该高度范围内的点会被当作可通行/空闲证据。
    free_z_min: float = -1.30
    free_z_max: float = -0.35
    ground_reference_z: float = -1.30
    ground_cell_size: float = 0.5
    # 静态图保留原始障碍边界；机器人足迹和安全距离由 Nav2 统一处理。
    occupied_dilation: int = 0
    occupied_closing_iterations: int = 1
    occupied_despeckle_neighbors: int = 1
    # 扩图时一次多预留一些边界，避免机器人每越过一格就复制整张栅格。
    grid_expansion_padding: float = 5.0
    # 单帧只允许使用距当前边界不超过该距离的点触发扩图。Livox 的有效近场
    # 已远小于该值，因此这主要用于拦截坐标跳变和极远离群点。
    max_grid_expansion_per_frame: float = 40.0
    # 限制完整投影的栅格内存，并保持在 App/RC 的单帧传输容量以内。
    max_live_grid_cells: int = 4_000_000
    # FreeDOM 保存的完整静态快照；实时与保存共享同一投影函数。
    pcd_input_path: Path = field(
        default_factory=lambda: indoor_slam_path("data", "PCD", "scans.pcd")
    )
    map_store_root: Path = Path("/var/lib/bxi/maps")
    # One budget for freezing the backend snapshot and writing all artifacts.
    save_timeout_sec: float = 105.0
    scan_context_required: bool = False


class MappingDiagnostics:
    """Bounded, process-local diagnostics; never part of the map/status contract."""

    PERIOD_SEC = 5.0
    COUNTERS = (
        "snapshot_rx", "inactive_snapshots", "projected_snapshots", "points_input",
        "points_nonfinite", "points_oob", "points_height_rejected",
        "points_ground_supported", "points_ground_fallback",
        "projected_occupied_cells", "projected_free_cells", "expansion_cap_hits",
        "tf_errors", "decode_errors", "projection_errors", "publish_errors",
        "map_pub", "content_samples", "sampled_content_changes",
    )

    def __init__(self, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self._counts = dict.fromkeys(self.COUNTERS, 0)
            self._previous_counts = self._counts.copy()
            self._last: dict[str, float] = {}
            self._last_report_at: float | None = None
            self._reported_active = False
            self._signature: tuple[Any, ...] | None = None
            self._map_stamp = ""
            self._snapshot_stamp = ""
            self._last_error = ""

    def record(self, event: str, *, stamp: str = "", **counts: int) -> None:
        with self._lock:
            self._counts[event] += 1
            self._last[event] = self._clock()
            for name, count in counts.items():
                self._counts[name] += count
            if event == "snapshot_rx":
                self._snapshot_stamp = stamp

    def error(self, event: str, exc: Exception) -> str:
        with self._lock:
            self._counts[event] += 1
            self._last["error"] = self._clock()
            self._last_error = (
                f"{event}: {type(exc).__name__}: {exc}"
                .replace("\n", "\\n").replace("\r", "\\r")[:240]
            )
            return self._last_error

    def published(self, payload: bytes, snapshot: dict[str, Any], stamp: str) -> None:
        with self._lock:
            now = self._clock()
            self._counts["map_pub"] += 1
            self._last["map_pub"] = now
            self._map_stamp = stamp
            sampled_at = self._last.get("content_samples")
            if sampled_at is not None and now - sampled_at < self.PERIOD_SEC:
                return
            # Hash only the bytes already made for publication, at most once/5 s.
            # This is sampled content progress, not a revision count per frame.
            signature = (
                snapshot["width"], snapshot["height"], snapshot["resolution"],
                snapshot["origin_x"], snapshot["origin_y"], zlib.crc32(payload),
            )
            self._counts["content_samples"] += 1
            self._last["content_samples"] = now
            if signature != self._signature:
                self._counts["sampled_content_changes"] += 1
                self._last["sampled_content_changes"] = now
                self._signature = signature

    def summary(self, status: dict[str, Any]) -> str | None:
        with self._lock:
            now = self._clock()
            active = status["state"] in {"mapping", "paused", "saving"}
            if not active and not self._reported_active:
                return None
            if (active and self._last_report_at is not None
                    and now - self._last_report_at < self.PERIOD_SEC):
                return None
            elapsed = (now - self._last_report_at
                       if self._last_report_at is not None else 0.0)
            ages = {
                name: round(now - self._last[name], 2) if name in self._last else None
                for name in ("snapshot_rx", "projected_snapshots", "map_pub",
                             "content_samples", "sampled_content_changes", "error")
            }
            data = {
                "stage": "slam", "state": status["state"],
                "session": status["session_id"], "base_map": status["base_map_id"],
                "grid": [status["width"], status["height"]],
                "resolution": status["resolution"],
                "window_s": round(elapsed, 2),
                "delta": {key: value - self._previous_counts[key]
                          for key, value in self._counts.items()},
                "map_pub_total": self._counts["map_pub"], "age_s": ages,
                "snapshot_stamp": self._snapshot_stamp, "map_stamp": self._map_stamp,
                "content_crc32": (f"{self._signature[-1]:08x}"
                                  if self._signature is not None else None),
                "last_observed_error": self._last_error,
                "session_error": status["last_error"][:240],
            }
            self._last_report_at = now
            self._reported_active = active
            self._previous_counts = self._counts.copy()
            return "[map_diag] " + json.dumps(data, ensure_ascii=True, separators=(",", ":"))


def static_snapshot_topic(session_id: str) -> str:
    """Each internal UUID gets its own DDS writer history."""
    return "/mapping/static_cloud/session_" + session_id.encode("utf-8").hex()


def local_ground_heights(points: np.ndarray, cell_size: float) -> np.ndarray:
    """Estimate a supported local floor from this complete cloud; NaN is unknown.

    World-anchored tiles make the reference independent of robot pose and map
    expansion. A low percentile resists isolated low returns; planar XY support
    rejects wall bottoms. Nearby lower ground takes precedence over tabletops.
    Large isolated horizontal platforms remain ambiguous without visible floor.
    """
    unknown = np.full(len(points), np.nan)
    if not len(points):
        return unknown
    xy = points[:, :2].astype(np.float64)
    tiles = np.floor(xy / cell_size).astype(np.int64)
    tiles -= tiles.min(axis=0)
    width, height = (int(v) + 1 for v in tiles.max(axis=0))
    size = width * height
    # Bound scratch memory even for sparse clouds with very distant points.
    if size > 1_000_000:
        return unknown
    index = tiles[:, 1] * width + tiles[:, 0]
    order = np.lexsort((points[:, 2], index))
    cells, starts, counts = np.unique(index[order], return_index=True, return_counts=True)
    low = np.full(size, np.nan)
    low[cells] = points[order[starts + counts // 10], 2]
    surface = np.abs(points[:, 2] - low[index]) <= 0.1
    surface_index = index[surface]
    # Cell-local moments avoid cancellation with large world coordinates.
    local_xy = np.remainder(xy[surface], cell_size)
    samples = np.bincount(surface_index, minlength=size)
    divisor = np.maximum(samples, 1)

    def mean(values: np.ndarray) -> np.ndarray:
        return np.bincount(surface_index, weights=values, minlength=size) / divisor

    x, y = local_xy.T
    mx, my = mean(x), mean(y)
    xx, yy, cross = mean(x * x) - mx * mx, mean(y * y) - my * my, mean(x * y) - mx * my
    minor_variance = (xx + yy - np.sqrt((xx - yy) ** 2 + 4 * cross ** 2)) / 2
    supported = (samples >= 6) & (minor_variance >= min(0.06, cell_size / 8) ** 2)
    # Require physical surface coverage, not a tile count: shifting a small
    # table across tile boundaries must not turn it into a floor. For a uniform
    # rectangle, 12 * sqrt(det(XY covariance)) is its area, also after rotation.
    area = np.minimum(12 * np.sqrt(np.maximum(xx * yy - cross * cross, 0)), cell_size ** 2)
    footprint = np.pad(np.where(supported, area, 0).reshape(height, width), 1)
    support_area = sum(footprint[dy:dy + height, dx:dx + width]
                       for dy in range(3) for dx in range(3))
    supported &= support_area.ravel() >= 1.25
    low[~supported] = np.inf
    low = low.reshape(height, width)
    padded = np.pad(low, 1, constant_values=np.inf)
    nearby = low.copy()
    for dy in range(3):
        for dx in range(3):
            np.minimum(nearby, padded[dy:dy + height, dx:dx + width], out=nearby)
    ground = nearby.ravel()[index]
    missing = ~np.isfinite(ground)
    ground[missing] = np.nan
    if np.any(missing) and np.any(supported):
        # Extend a consistent floor reference to sparse neighboring tiles.
        # Only recover returns near that floor, leaving higher returns alone.
        missing_cells, inverse = np.unique(index[missing], return_inverse=True)
        rows, cols = np.divmod(missing_cells, width)
        padded = np.pad(low, 2, constant_values=np.inf)
        lower = np.full(len(missing_cells), np.inf)
        upper = np.full(len(missing_cells), -np.inf)
        count = np.zeros(len(missing_cells), dtype=np.uint8)
        for dy in range(5):
            for dx in range(5):
                neighbor = padded[rows + dy, cols + dx]
                valid = np.isfinite(neighbor)
                np.minimum(lower, neighbor, out=lower)
                np.maximum(upper, neighbor, out=upper, where=valid)
                count += valid
        stable = (count >= 2) & (upper <= lower + 0.08)
        reference = lower.copy()
        reference[stable] = 0.5 * (lower[stable] + upper[stable])
        near_floor = stable[inverse] & (np.abs(points[missing, 2] - reference[inverse]) <= 0.05)
        ground[np.flatnonzero(missing)[near_floor]] = reference[inverse[near_floor]]
    return ground


def project_static_map(
    xyz: np.ndarray, config: MappingConfig, width: int, height: int,
) -> tuple[np.ndarray, int, dict[str, int]]:
    """Project one complete static cloud; no evidence survives from older clouds."""
    xyz = np.asarray(xyz)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError("static cloud must be an Nx3 array")
    finite = xyz[np.isfinite(xyz).all(axis=1)]
    inside = (
        (finite[:, 0] >= config.origin_x)
        & (finite[:, 0] < config.origin_x + width * config.resolution)
        & (finite[:, 1] >= config.origin_y)
        & (finite[:, 1] < config.origin_y + height * config.resolution)
    )
    points = finite[inside]
    ix = np.floor((points[:, 0] - config.origin_x) / config.resolution).astype(np.int64)
    iy = np.floor((points[:, 1] - config.origin_y) / config.resolution).astype(np.int64)
    # Float32 input at the upper boundary can round the quotient to width/height.
    valid = (ix >= 0) & (ix < width) & (iy >= 0) & (iy < height)
    ix, iy, z = ix[valid], iy[valid], points[valid, 2]
    ground = local_ground_heights(
        points[valid], max(0.5, config.ground_cell_size, config.resolution),
    )
    supported = np.isfinite(ground)
    z = np.where(supported, z - ground + config.ground_reference_z, z)
    occ = (z >= config.occupied_z_min) & (z <= config.occupied_z_max)
    free = (z >= config.free_z_min) & (z <= config.free_z_max)
    occupied_cells = unique_grid_cells(ix[occ], iy[occ], width)
    free_cells = unique_grid_cells(ix[free], iy[free], width)
    free_cells = np.setdiff1d(free_cells, occupied_cells, assume_unique=True)
    occupied = np.zeros((height, width), dtype=bool)
    occupied.ravel()[occupied_cells] = True
    occupied = clean_occupied_mask(
        occupied,
        closing_iterations=config.occupied_closing_iterations,
        min_neighbors=config.occupied_despeckle_neighbors,
    )
    for _ in range(max(config.occupied_dilation, 0)):
        occupied = _binary_dilate(occupied)
    # Retain the existing App convention: blank/unobserved pixels are free.
    grid = np.full((height, width), 254, dtype=np.uint8)
    grid[occupied] = 0
    counts = {
        "points_input": len(xyz),
        "points_nonfinite": len(xyz) - len(finite),
        "points_oob": len(finite) - len(z),
        "points_height_rejected": len(z) - int(np.count_nonzero(occ | free)),
        "points_ground_supported": int(np.count_nonzero(supported)),
        "points_ground_fallback": int(np.count_nonzero(~supported)),
        "projected_occupied_cells": int(occupied_cells.size),
        "projected_free_cells": int(free_cells.size),
    }
    return grid, int(occupied_cells.size + free_cells.size), counts


class MappingSession:
    """Thread-safe latest static snapshot and App session metadata."""

    def __init__(self, config: MappingConfig) -> None:
        self.config = config
        if (
            not np.isfinite(config.resolution) or config.resolution <= 0
            or not np.isfinite(config.size_x) or config.size_x <= 0
            or not np.isfinite(config.size_y) or config.size_y <= 0
            or not np.isfinite(config.origin_x) or not np.isfinite(config.origin_y)
            or config.max_live_grid_cells <= 0
            or not np.isfinite(config.save_timeout_sec) or config.save_timeout_sec <= 0
            or not np.isfinite(config.occupied_z_min)
            or not np.isfinite(config.occupied_z_max)
            or config.occupied_z_min > config.occupied_z_max
            or not np.isfinite(config.ground_reference_z)
            or not np.isfinite(config.ground_cell_size) or config.ground_cell_size <= 0
        ):
            raise ValueError("mapping grid geometry or height band is invalid")
        self._default_geometry = (
            float(config.resolution), float(config.size_x), float(config.size_y),
            float(config.origin_x), float(config.origin_y),
        )
        self._save_operation_lock = threading.RLock()
        self._save_deadline: float | None = None
        self.lock = threading.RLock()
        self.diagnostics = MappingDiagnostics()
        self.state = "idle"
        self._clear_session_metadata()
        self._restore_default_geometry()

    def start(
        self, map_name: str, session_id: str = "", base_map_id: str = "",
        *, preparing: bool = False,
    ) -> dict[str, Any]:
        clean_map_name = sanitize_map_name(map_name)
        clean_base_map_id = base_map_id.strip()
        if clean_base_map_id:
            sanitize_map_name(clean_base_map_id)
        with self.lock:
            if self.state == "saving":
                raise RuntimeError("mapping save is in progress")
            self._restore_default_geometry()
            self._clear_session_metadata()
            self.current_map_name = clean_map_name
            self.session_id = session_id.strip()
            # External IDs may repeat; the backend/DDS identity never does.
            self.internal_session_id = uuid.uuid4().hex
            self.base_map_id = clean_base_map_id
            try:
                if self.base_map_id:
                    self._inherit_parent_geometry()
            except Exception as exc:
                self._restore_default_geometry()
                self._clear_session_metadata()
                self.state = "error"
                self.last_error = str(exc)
                raise
            self.diagnostics.reset()
            self.state = "starting" if preparing else "mapping"
            return self.status()

    @property
    def target_frame(self) -> str:
        return "map" if self.base_map_id else "odom"

    @property
    def base_pcd_path(self) -> str:
        if not self.base_map_id:
            return ""
        return str((self.config.map_store_root / self.base_map_id / "map.pcd").resolve())

    def activate(self) -> None:
        with self.lock:
            if self.state != "starting":
                raise RuntimeError("mapping session is not preparing")
            self.state = "mapping"

    def pause(self, paused: bool) -> dict[str, Any]:
        with self.lock:
            if not self.current_map_name or self.state not in {"mapping", "paused"}:
                raise RuntimeError("no active mapping task")
            # FreeDOM owns pausing fusion. Its final/clear snapshot stays authoritative.
            self.state = "paused" if paused else "mapping"
            return self.status()

    def cancel(self) -> dict[str, Any]:
        with self.lock:
            if self.state == "saving":
                raise RuntimeError("mapping save is in progress")
            self._restore_default_geometry()
            self._clear_session_metadata()
            self.state = "cancelled"
            return self.status()

    def accepts_snapshot(self, internal_session_id: str, frame_id: str) -> bool:
        with self.lock:
            return (
                self.state in {"starting", "mapping", "paused"}
                and internal_session_id == self.internal_session_id
                and frame_id == self.target_frame
            )

    def active_pose_base_map_id(self) -> str | None:
        with self.lock:
            if self.state not in {"mapping", "paused", "saving"}:
                return None
            return self.base_map_id

    def ingest_xyz(
        self, xyz: np.ndarray, *, internal_session_id: str | None = None,
        frame_id: str | None = None, stamp_ns: int = 0,
    ) -> bool:
        with self.lock:
            epoch = internal_session_id or self.internal_session_id
            frame = frame_id or self.target_frame
            if not self.accepts_snapshot(epoch, frame):
                return False
            self._replace_static_cloud(xyz)
            self.snapshot_stamp_ns = stamp_ns
            return True

    def _replace_static_cloud(self, xyz: np.ndarray) -> None:
        xyz = np.asarray(xyz, dtype=np.float32)
        if xyz.ndim != 2 or xyz.shape[1] != 3:
            raise ValueError("static cloud must be an Nx3 array")
        finite = xyz[np.isfinite(xyz).all(axis=1)]
        if self.base_map_id and finite.size:
            self._expand_to_include(finite)
        grid, known_cells, counts = project_static_map(
            xyz, self.config, self.width, self.height,
        )
        self.static_xyz = finite.copy()
        self.grid = grid
        self.cells_known = known_cells
        self.diagnostics.record("projected_snapshots", **counts)

    def _expand_to_include(self, xyz: np.ndarray) -> None:
        cfg = self.config
        resolution = cfg.resolution
        current_max_x = cfg.origin_x + self.width * resolution
        current_max_y = cfg.origin_y + self.height * resolution
        outside = (
            (xyz[:, 0] < cfg.origin_x) | (xyz[:, 0] >= current_max_x)
            | (xyz[:, 1] < cfg.origin_y) | (xyz[:, 1] >= current_max_y)
        )
        if not np.any(outside):
            return

        max_step = max(float(cfg.max_grid_expansion_per_frame), resolution)
        candidates = xyz[
            outside
            & (xyz[:, 0] >= cfg.origin_x - max_step)
            & (xyz[:, 0] <= current_max_x + max_step)
            & (xyz[:, 1] >= cfg.origin_y - max_step)
            & (xyz[:, 1] <= current_max_y + max_step)
        ]
        if candidates.size == 0:
            return

        padding = max(float(cfg.grid_expansion_padding), 0.0)
        candidate_min_x = float(np.min(candidates[:, 0]))
        candidate_min_y = float(np.min(candidates[:, 1]))
        candidate_max_x = float(np.max(candidates[:, 0]))
        candidate_max_y = float(np.max(candidates[:, 1]))
        min_x = (
            min(cfg.origin_x, candidate_min_x - padding)
            if candidate_min_x < cfg.origin_x else cfg.origin_x
        )
        min_y = (
            min(cfg.origin_y, candidate_min_y - padding)
            if candidate_min_y < cfg.origin_y else cfg.origin_y
        )
        max_x = (
            max(current_max_x, candidate_max_x + padding + resolution)
            if candidate_max_x >= current_max_x else current_max_x
        )
        max_y = (
            max(current_max_y, candidate_max_y + padding + resolution)
            if candidate_max_y >= current_max_y else current_max_y
        )
        new_origin_x = np.floor(min_x / resolution) * resolution
        new_origin_y = np.floor(min_y / resolution) * resolution
        new_width = int(np.ceil((max_x - new_origin_x) / resolution))
        new_height = int(np.ceil((max_y - new_origin_y) / resolution))
        if (
            new_width == self.width
            and new_height == self.height
            and np.isclose(new_origin_x, cfg.origin_x)
            and np.isclose(new_origin_y, cfg.origin_y)
        ):
            return
        if new_width <= 0 or new_height <= 0:
            return
        if new_width * new_height > cfg.max_live_grid_cells:
            # 容量上限只阻止扩容；当前范围内仍用本次完整快照重新投影。
            self.diagnostics.record("expansion_cap_hits")
            return
        self.width = new_width
        self.height = new_height
        cfg.origin_x = float(new_origin_x)
        cfg.origin_y = float(new_origin_y)
        cfg.size_x = new_width * resolution
        cfg.size_y = new_height * resolution

    def _inherit_parent_geometry(self) -> None:
        record_path = self.config.map_store_root / f"{self.base_map_id}.json"
        try:
            grid = json.loads(record_path.read_text(encoding="utf-8"))["grid"]
            width, height = int(grid["width"]), int(grid["height"])
            resolution = float(grid["resolution"])
            origin_x = float(grid.get("origin_x", 0.0))
            origin_y = float(grid.get("origin_y", 0.0))
        except (OSError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError(f"failed to load parent grid geometry {self.base_map_id}: {exc}") from exc
        if (
            width <= 0 or height <= 0 or width * height > self.config.max_live_grid_cells
            or not np.isfinite(resolution) or resolution <= 0
            or not np.isfinite(origin_x) or not np.isfinite(origin_y)
        ):
            raise RuntimeError("parent grid geometry exceeds configured capacity or is invalid")
        self.width, self.height = width, height
        self.config.resolution = resolution
        self.config.origin_x, self.config.origin_y = origin_x, origin_y
        self.config.size_x, self.config.size_y = width * resolution, height * resolution
        # Parent obstacle pixels are intentionally not imported. FreeDOM seeds its PCD.
        self.grid = np.full((height, width), 254, dtype=np.uint8)

    def save_with_cloud_snapshot(
        self, flush_cloud: Callable[[], Any], map_name: str | None = None,
    ) -> dict[str, Any]:
        """Freeze once and project exactly the PCD returned by the backend.

        Concurrent gateway retries serialize here. A successful retry reuses
        the existing bundle; a failed write can retry the still-frozen backend.
        """
        with self._save_operation_lock:
            cached = self._completed_save_result()
            if cached is not None:
                return cached
            self._begin_save(map_name)
            try:
                metadata = flush_cloud()
                descriptor_path = None
                if isinstance(metadata, dict):
                    self.snapshot_stamp_ns = int(metadata["stamp_ns"])
                    if metadata.get("descriptor_path"):
                        descriptor_path = Path(metadata["descriptor_path"])
                return self._finish_save(descriptor_path)
            except Exception as exc:
                self._mark_save_failed(exc)
                raise

    def save(self, map_name: str | None = None) -> dict[str, Any]:
        """Package an already-frozen PCD (also used by non-ROS callers)."""
        return self.save_with_cloud_snapshot(lambda: None, map_name)

    def _completed_save_result(self) -> dict[str, Any] | None:
        with self.lock:
            if self.state != "saved":
                return None
            paths = (self.last_map_pgm_path, self.last_map_yaml_path,
                     self.last_relocalization_pcd_path)
            if self.last_scan_context_path or self.config.scan_context_required:
                paths += (self.last_scan_context_path,)
            if any(not value or not Path(value).is_file() for value in paths):
                return None
            return dict(self.status(), success=True)

    def _begin_save(self, map_name: str | None) -> None:
        with self.lock:
            cleaned = sanitize_map_name(map_name) if map_name is not None else self.current_map_name
            if not cleaned:
                raise RuntimeError("map_name is required before saving")
            if self.state == "saving":
                raise RuntimeError("mapping save is already in progress")
            if self.state not in {"mapping", "paused", "error"} or not self.internal_session_id:
                raise RuntimeError("no active mapping task to save")
            self.current_map_name = cleaned
            self.state = "saving"
            self.last_error = ""
            self._save_deadline = time.monotonic() + self.config.save_timeout_sec

    def remaining_save_time(self) -> float:
        deadline = self._save_deadline
        remaining = (deadline - time.monotonic()) if deadline is not None else self.config.save_timeout_sec
        if remaining <= 0:
            raise RuntimeError("mapping save exceeded its time budget")
        return remaining

    def _finish_save(self, descriptor_path: Path | None = None) -> dict[str, Any]:
        self.remaining_save_time()
        pcd_input = self.config.pcd_input_path.resolve()
        if self.config.scan_context_required and descriptor_path is None:
            raise RuntimeError("Scan Context snapshot is required before saving this map")
        if descriptor_path is not None:
            expected = Path(str(pcd_input) + ".scdb")
            if descriptor_path.resolve() != expected or not expected.is_file():
                raise RuntimeError("Scan Context snapshot path does not match the frozen PCD")
            if expected.stat().st_size == 0:
                raise RuntimeError("Scan Context snapshot file is empty")
        output_dir = self.config.output_dir.resolve() / ".staging" / self.internal_session_id
        output_dir.mkdir(parents=True, exist_ok=True)
        pcd_path = output_dir / "map.pcd"
        pcd_partial = output_dir / "map.pcd.partial"
        # Copy, then read that exact copy: never rewrite/filter fields in the PCD.
        shutil.copyfile(pcd_input, pcd_partial)
        descriptor_output = output_dir / "map.pcd.scdb"
        descriptor_partial = output_dir / "map.pcd.scdb.partial"
        if descriptor_path is not None:
            shutil.copyfile(descriptor_path, descriptor_partial)
        xyz = read_binary_pcd_xyz(pcd_partial)
        self.remaining_save_time()
        with self.lock:
            self._replace_static_cloud(xyz)
        pgm_path = output_dir / f"{self.current_map_name}.pgm"
        yaml_path = output_dir / f"{self.current_map_name}.yaml"
        self._write_frozen_grid_map(pgm_path, yaml_path)
        self.remaining_save_time()
        os.replace(pcd_partial, pcd_path)
        if descriptor_path is not None:
            os.replace(descriptor_partial, descriptor_output)
        with self.lock:
            self.last_map_pgm_path = str(pgm_path)
            self.last_map_yaml_path = str(yaml_path)
            self.last_relocalization_pcd_path = str(pcd_path)
            self.last_scan_context_path = str(descriptor_output) if descriptor_path is not None else ""
            self.state = "saved"
            self.last_error = ""
            self._save_deadline = None
            return dict(self.status(), success=True)

    def _mark_save_failed(self, exc: Exception) -> None:
        with self.lock:
            if self.state == "saving":
                self.state = "error"
                self.last_error = str(exc)
            self._save_deadline = None

    def status(self) -> dict[str, Any]:
        with self.lock:
            return {
                "state": self.state, "current_map_name": self.current_map_name,
                "map_pgm_path": self.last_map_pgm_path or (
                    str(self.config.output_dir / f"{self.current_map_name}.pgm")
                    if self.current_map_name else ""),
                "map_yaml_path": self.last_map_yaml_path or (
                    str(self.config.output_dir / f"{self.current_map_name}.yaml")
                    if self.current_map_name else ""),
                "relocalization_pcd_path": self.last_relocalization_pcd_path,
                "cells_known": self.cells_known, "resolution": self.config.resolution,
                "width": self.width, "height": self.height, "last_error": self.last_error,
                "session_id": self.session_id, "base_map_id": self.base_map_id,
            }

    def _restore_default_geometry(self) -> None:
        resolution, size_x, size_y, origin_x, origin_y = self._default_geometry
        width, height = int(round(size_x / resolution)), int(round(size_y / resolution))
        if width <= 0 or height <= 0 or width * height > self.config.max_live_grid_cells:
            raise ValueError("default mapping grid exceeds configured capacity")
        self.config.resolution = resolution
        self.config.size_x, self.config.size_y = size_x, size_y
        self.config.origin_x, self.config.origin_y = origin_x, origin_y
        self.width, self.height = width, height
        self.grid = np.full((height, width), 254, dtype=np.uint8)
        self.static_xyz = np.empty((0, 3), dtype=np.float32)
        self.cells_known = 0

    def _clear_session_metadata(self) -> None:
        self.current_map_name = ""
        self.session_id = ""
        self.internal_session_id = ""
        self.base_map_id = ""
        self.last_error = ""
        self.last_map_pgm_path = ""
        self.last_map_yaml_path = ""
        self.last_relocalization_pcd_path = ""
        self.last_scan_context_path = ""
        self.snapshot_stamp_ns = 0

    def _write_frozen_grid_map(self, pgm_path: Path, yaml_path: Path) -> None:
        with self.lock:
            grid = self.grid.copy()
            width, height = self.width, self.height
            resolution = self.config.resolution
            origin_x, origin_y = self.config.origin_x, self.config.origin_y
        pgm_partial = pgm_path.with_suffix(pgm_path.suffix + ".partial")
        yaml_partial = yaml_path.with_suffix(yaml_path.suffix + ".partial")
        pgm_partial.write_bytes(
            f"P5\n{width} {height}\n255\n".encode("ascii") + np.flipud(grid).tobytes()
        )
        yaml_partial.write_text(
            f'image: {json.dumps(pgm_path.name)}\n'
            "mode: trinary\n"
            f"resolution: {resolution:.12g}\n"
            f"origin: [{origin_x:.12g}, {origin_y:.12g}, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
            encoding="utf-8",
        )
        os.replace(pgm_partial, pgm_path)
        os.replace(yaml_partial, yaml_path)

    def occupancy_grid_snapshot(
        self, *, preview: bool = False, active_only: bool = False,
    ) -> dict[str, Any]:
        with self.lock:
            if active_only and self.state not in {"mapping", "paused", "saving"}:
                return {"state": self.state}
            cells = np.where(self.grid == 0, 100, 0).astype(np.int8)
            return {
                "state": self.state, "resolution": float(self.config.resolution),
                "width": self.width, "height": self.height,
                "origin_x": float(self.config.origin_x), "origin_y": float(self.config.origin_y),
                "stamp_ns": self.snapshot_stamp_ns, "cells": cells,
            }


def run_ros(args: argparse.Namespace, session: MappingSession) -> None:
    # ROS 相关依赖只在实际启动 ROS 模式时导入，便于单元测试直接加载纯逻辑。
    import rclpy
    from bxi_nav_interfaces.action import BuildMap
    from bxi_nav_interfaces.msg import MappingStatus, NavPose
    from bxi_nav_interfaces.srv import ClearTerrain, SaveMap
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rcl_interfaces.srv import SetParameters
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Float32
    from std_srvs.srv import SetBool, Trigger
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    class MappingControlNode(Node):
        """Project session-scoped FreeDOM snapshots and expose the App contract."""

        def __init__(self) -> None:
            super().__init__("mapping_control_node")
            self.callback_group = ReentrantCallbackGroup()
            self.goal_active = False
            self.active_goal_handle = None
            self.completed_build_result: dict[str, Any] | None = None
            self.build_done = threading.Event()
            self.build_lock = threading.RLock()
            # Backend changes and their completion effects form one transaction.
            self.control_lock = threading.Lock()
            self.pending_backend_calls: list[Any] = []
            self.map_publish_lock = threading.Lock()
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.last_pose_tf_warning_at = 0.0
            cloud_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5,
                durability=QoSDurabilityPolicy.VOLATILE,
            )
            status_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.status_pub = self.create_publisher(MappingStatus, "/mapping/status", status_qos)
            # 建图模式不启动整套 bxi_nav/Nav2，但 App 的轻量 /scan 仍需要机器人
            # 位姿才能投影到地图坐标。直接把 Point-LIO 里程计转换成与导航模式
            # 相同的 /nav/pose 契约，避免为了一个位姿额外拉起整套导航管线。
            self.pose_pub = self.create_publisher(NavPose, "/nav/pose", status_qos)
            # terrain_analysis maintains a separate rolling collision cloud.
            # Keep App terrain clears aligned with the PID planner's cloud.
            self.terrain_clear_pub = self.create_publisher(
                Float32, "/map_clearing", 10
            )
            # 实时建图栅格 → /map（App 建图画面靠它，接口契约 §6.1/§8 要求
            # reliable + transient_local，volatile 会被网关的订阅静默不兼容）。
            # 仅在建图会话活跃时发布；状态和地图使用独立定时器，避免 Action
            # feedback 重复构图，也让实时预览能稳定达到 2Hz。会话结束即销毁
            # 发布器——把 latched 帧从 DDS 撤掉，避免与 nav2 map_server 的静态
            # 先验图在 /map 上双 latch 打架。
            self.map_qos = status_qos
            self.map_pub = None
            self.static_cloud_sub = None
            self.snapshot_group = MutuallyExclusiveCallbackGroup()
            self.create_subscription(Odometry, args.odometry_topic, self.on_odometry, cloud_qos)
            self.build_server = ActionServer(self, BuildMap, "/mapping/build",
                execute_callback=self.execute_build,
                goal_callback=self.on_build_goal,
                cancel_callback=self.on_build_cancel,
                callback_group=self.callback_group,
            )
            self.create_service(SetBool, "/mapping/pause", self.on_pause, callback_group=self.callback_group)
            self.create_service(SaveMap, "/mapping/save", self.on_save, callback_group=self.callback_group)
            self.create_service(ClearTerrain, "/mapping/clear_terrain", self.on_clear_terrain,
                callback_group=self.callback_group)
            self.point_lio_start_client = self.create_client(Trigger, "/point_lio/mapping/start",
                callback_group=self.callback_group)
            self.point_lio_pause_client = self.create_client(SetBool, "/point_lio/mapping/pause",
                callback_group=self.callback_group)
            self.point_lio_cancel_client = self.create_client(Trigger, "/point_lio/mapping/cancel",
                callback_group=self.callback_group)
            self.freedom_parameters = self.create_client(
                SetParameters, args.freedom_node.rstrip("/") + "/set_parameters",
                callback_group=self.callback_group)
            self.freedom_start_client = self.create_client(Trigger, "/freedom/mapping/start",
                callback_group=self.callback_group)
            self.freedom_pause_client = self.create_client(SetBool, "/freedom/mapping/pause",
                callback_group=self.callback_group)
            self.freedom_save_client = self.create_client(Trigger, "/freedom/mapping/save",
                callback_group=self.callback_group)
            self.freedom_cancel_client = self.create_client(Trigger, "/freedom/mapping/cancel",
                callback_group=self.callback_group)
            self.freedom_clear_client = self.create_client(ClearTerrain, "/freedom/mapping/clear_terrain",
                callback_group=self.callback_group)
            if args.scan_context_node:
                self.scan_context_parameters = self.create_client(
                    SetParameters, args.scan_context_node.rstrip("/") + "/set_parameters",
                    callback_group=self.callback_group)
                self.scan_context_start_client = self.create_client(
                    Trigger, "/scan_context/mapping/start", callback_group=self.callback_group)
                self.scan_context_pause_client = self.create_client(
                    SetBool, "/scan_context/mapping/pause", callback_group=self.callback_group)
                self.scan_context_save_client = self.create_client(
                    Trigger, "/scan_context/mapping/save", callback_group=self.callback_group)
                self.scan_context_cancel_client = self.create_client(
                    Trigger, "/scan_context/mapping/cancel", callback_group=self.callback_group)
            self.create_timer(args.status_period, self.publish_status, callback_group=self.callback_group)
            self.create_timer(args.map_period, self.publish_live_map, callback_group=self.callback_group)
            self.get_logger().info(
                "mapping control ready: "
                f"build_action=/mapping/build, pause_service=/mapping/pause, "
                f"save_service=/mapping/save, clear_service=/mapping/clear_terrain, "
                f"status_topic=/mapping/status, "
                f"static_cloud_topics=/mapping/static_cloud/session_*, freedom_node={args.freedom_node}"
            )
            self.publish_status()
            self.publish_live_map()

        def on_odometry(self, msg: Odometry) -> None:
            base_map_id = session.active_pose_base_map_id()
            if base_map_id is None:
                return

            # Point-LIO odometry is odom -> body_raw.  body_raw follows the
            # upside-down LiDAR/IMU mounting and is not the same physical pose
            # as the REP-103 base_link used by Nav2 and by the App marker.
            # Always resolve the configured robot frame through TF so new-map
            # and extend-map sessions publish the same robot definition.
            target_frame = (
                "map" if base_map_id else (msg.header.frame_id or "odom")
            )
            try:
                transform = self.tf_buffer.lookup_transform(
                    target_frame, args.robot_frame, Time())
                position = transform.transform.translation
                orientation = transform.transform.rotation
            except TransformException as exc:
                now = time.monotonic()
                if now - self.last_pose_tf_warning_at > 5.0:
                    self.get_logger().warning(
                        f"waiting for {target_frame}<-{args.robot_frame} "
                        f"pose: {exc}"
                    )
                    self.last_pose_tf_warning_at = now
                return

            try:
                yaw = quaternion_to_yaw((
                    orientation.x,
                    orientation.y,
                    orientation.z,
                    orientation.w,
                ))
            except ValueError as exc:
                self.get_logger().warning(f"skip invalid mapping pose: {exc}")
                return

            pose = NavPose()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = "map"
            pose.x = float(position.x)
            pose.y = float(position.y)
            pose.yaw = yaw
            pose.twist = msg.twist.twist
            self.pose_pub.publish(pose)

        def on_static_cloud(self, msg: PointCloud2, internal_session_id: str) -> None:
            session.diagnostics.record(
                "snapshot_rx",
                stamp=f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}",
            )
            if not session.accepts_snapshot(internal_session_id, msg.header.frame_id):
                session.diagnostics.record("inactive_snapshots")
                return
            try:
                # Empty full snapshots must clear the previous grid too.
                if msg.width * msg.height == 0:
                    points = np.empty((0, 3), dtype=np.float32)
                else:
                    points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"))
                    points = np.asarray(points).reshape(-1, 3)
            except Exception as exc:
                error = session.diagnostics.error("decode_errors", exc)
                self.get_logger().error(f"[map_diag] stage=slam {error}")
                return
            try:
                session.ingest_xyz(
                    points, internal_session_id=internal_session_id,
                    frame_id=msg.header.frame_id,
                    stamp_ns=msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                )
            except Exception as exc:
                error = session.diagnostics.error("projection_errors", exc)
                self.get_logger().error(f"[map_diag] stage=slam {error}")

        def _subscribe_static_map(self) -> None:
            self._destroy_static_subscription()
            epoch = session.internal_session_id
            self.static_cloud_sub = self.create_subscription(
                PointCloud2, static_snapshot_topic(epoch),
                lambda msg: self.on_static_cloud(msg, epoch), self.map_qos,
                callback_group=self.snapshot_group,
            )

        def _destroy_static_subscription(self) -> None:
            if self.static_cloud_sub is not None:
                self.destroy_subscription(self.static_cloud_sub)
                self.static_cloud_sub = None

        def _configure_freedom(self) -> None:
            self._configure_backend(self.freedom_parameters, "FreeDOM")

        def _configure_scan_context(self) -> None:
            if args.scan_context_node:
                self._configure_backend(self.scan_context_parameters, "Scan Context")

        def _configure_backend(self, client, name: str) -> None:
            deadline = time.monotonic() + 10.0
            while rclpy.ok() and not client.wait_for_service(timeout_sec=0.1):
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"timeout waiting for {name} parameters")
            values = {
                "session_id": session.internal_session_id,
                "base_pcd_path": session.base_pcd_path,
                "target_frame": session.target_frame,
                "output_path": str(session.config.pcd_input_path.resolve()),
            }
            request = SetParameters.Request()
            request.parameters = [
                Parameter(name, value=value).to_parameter_msg() for name, value in values.items()
            ]
            future = client.call_async(request)
            result = self._wait_future(future, f"configure {name}", deadline)
            if len(result.results) != len(values) or any(not item.successful for item in result.results):
                reasons = "; ".join(item.reason for item in result.results if not item.successful)
                raise RuntimeError(f"failed to configure {name}: {reasons}")

        def _scan_context_metadata(self, message: str) -> dict[str, Any]:
            metadata = json.loads(message)
            output_path = str(session.config.pcd_input_path.resolve())
            expected = {
                "session_id": session.internal_session_id,
                "frame_id": session.target_frame,
                "output_path": output_path,
                "descriptor_path": output_path + ".scdb",
            }
            if not isinstance(metadata, dict) or any(
                metadata.get(key) != value for key, value in expected.items()
            ):
                raise RuntimeError("Scan Context returned a database for a different session/frame/path")
            for key in ("stamp_ns", "keyframes"):
                if type(metadata.get(key)) is not int or metadata[key] < 0:
                    raise RuntimeError(f"Scan Context returned invalid {key}")
            if metadata["keyframes"] == 0:
                self.get_logger().warning(
                    "Scan Context database is empty; this map requires an initial pose")
            return metadata

        def _freedom_metadata(self, message: str) -> dict[str, Any]:
            metadata = json.loads(message)
            expected = {
                "session_id": session.internal_session_id,
                "frame_id": session.target_frame,
                "output_path": str(session.config.pcd_input_path.resolve()),
                "snapshot_topic": static_snapshot_topic(session.internal_session_id),
            }
            if any(metadata.get(key) != value for key, value in expected.items()):
                raise RuntimeError("FreeDOM returned a snapshot for a different session/frame/path")
            for key in ("stamp_ns", "revision", "point_count"):
                if not isinstance(metadata.get(key), int) or metadata[key] < 0:
                    raise RuntimeError(f"FreeDOM returned invalid {key}")
            return metadata

        def _freeze_static_map(self) -> dict[str, Any]:
            # Stop descriptor capture before freezing the PCD. A failed save
            # retries these same frozen inputs instead of recording later scans.
            if args.scan_context_node:
                self._call_set_bool(
                    self.scan_context_pause_client, True, "pause Scan Context before saving",
                    timeout_sec=session.remaining_save_time(),
                )
            message = self._call_trigger(
                self.freedom_save_client, "freeze and save FreeDOM static map",
                timeout_sec=session.remaining_save_time(),
            )
            metadata = self._freedom_metadata(message)
            if args.scan_context_node:
                descriptor = self._scan_context_metadata(self._call_trigger(
                    self.scan_context_save_client, "save Scan Context database",
                    timeout_sec=session.remaining_save_time(),
                ))
                metadata["descriptor_path"] = descriptor["descriptor_path"]
            return metadata

        def _cancel_backends(self) -> None:
            errors = []
            clients = [
                (self.freedom_cancel_client, "cancel FreeDOM mapping"),
                (self.point_lio_cancel_client, "cancel Point-LIO mapping preprocessing"),
            ]
            if args.scan_context_node:
                clients.insert(0, (self.scan_context_cancel_client, "cancel Scan Context mapping"))
            for client, name in clients:
                try:
                    self._call_trigger(client, name)
                except Exception as exc:
                    errors.append(str(exc))
            self._destroy_static_subscription()
            if errors:
                raise RuntimeError("; ".join(errors))

        def on_build_goal(self, goal_request: BuildMap.Goal) -> GoalResponse:
            # 同一时间只允许一个建图会话，避免多个 App 客户端互相覆盖地图名和累计数据。
            try:
                sanitize_map_name(goal_request.map_name)
            except ValueError as exc:
                self.get_logger().error(f"reject mapping goal: {exc}")
                return GoalResponse.REJECT
            with self.build_lock:
                if self.goal_active:
                    self.get_logger().warn("reject mapping goal: another build goal is active")
                    return GoalResponse.REJECT
                self.goal_active = True
                return GoalResponse.ACCEPT

        def on_build_cancel(self, goal_handle) -> CancelResponse:
            # 取消 action 表示丢弃未保存数据；execute_build 会完成真正的清理和返回。
            return CancelResponse.ACCEPT

        def execute_build(self, goal_handle) -> BuildMap.Result:
            # build action 是一次建图会话：start 后持续 feedback，直到 save 成功或 action cancel。
            started_at = time.monotonic()
            with self.build_lock:
                self.active_goal_handle = goal_handle
                self.completed_build_result = None
                self.build_done.clear()

            with self.control_lock:
                setup_started = False
                try:
                    self._check_pending_backend_calls()
                    setup_started = True
                    session.start(
                        goal_handle.request.map_name,
                        goal_handle.request.session_id,
                        goal_handle.request.base_map_id,
                        preparing=True,
                    )
                    self._subscribe_static_map()
                    self._configure_freedom()
                    self._configure_scan_context()
                    self._call_trigger(self.point_lio_start_client,
                        "start Point-LIO mapping preprocessing")
                    self._freedom_metadata(self._call_trigger(
                        self.freedom_start_client, "start FreeDOM mapping", timeout_sec=30.0))
                    if args.scan_context_node:
                        self._call_trigger(
                            self.scan_context_start_client, "start Scan Context mapping",
                            timeout_sec=30.0)
                    session.activate()
                except Exception as exc:
                    if setup_started:
                        try:
                            self._cancel_backends()
                        except Exception as cleanup_error:
                            self.get_logger().error(f"mapping startup rollback failed: {cleanup_error}")
                        session.cancel()
                    session.last_error = str(exc)
                    self.get_logger().error(f"mapping build failed to start: {exc}")
                    goal_handle.abort()
                    self.publish_status()
                    self._clear_active_goal()
                    return self._build_action_result(False, str(exc), "", "", "")

            self.publish_status()
            while rclpy.ok():
                # 保存结果优先于取消：保存已经落盘的数据不应被随后到达的
                # 取消请求丢弃，App 会拿到保存结果而不是 "cancelled"。
                with self.build_lock:
                    completed = self.completed_build_result
                if completed is not None:
                    self.publish_status()
                    success = bool(completed.get("success", False))
                    message = str(completed.get("message", "")).strip()
                    if not message:
                        message = "map saved" if success else "mapping save failed"
                    (goal_handle.succeed if success else goal_handle.abort)()
                    result = self._build_action_result(
                        success,
                        message,
                        str(completed.get("map_pgm_path", "")),
                        str(completed.get("map_yaml_path", "")),
                        str(completed.get("relocalization_pcd_path", "")),
                    )
                    self._clear_active_goal()
                    return result

                if goal_handle.is_cancel_requested:
                    # A save/pause/clear may still be completing RPCs. Do not let
                    # cancellation or the next session interleave with that work.
                    if not self.control_lock.acquire(blocking=False):
                        self.build_done.wait(args.status_period)
                        continue
                    try:
                        with self.build_lock:
                            if self.completed_build_result is not None:
                                continue
                        session.cancel()
                        try:
                            self._cancel_backends()
                        except Exception as exc:
                            session.last_error = str(exc)
                            self.get_logger().error(f"mapping backend cancel failed: {exc}")
                        goal_handle.canceled()
                        self.publish_status()
                        result = self._build_action_result(
                            False, "mapping cancelled", "", "", "")
                        self._clear_active_goal()
                        return result
                    finally:
                        self.control_lock.release()

                goal_handle.publish_feedback(self._build_feedback(started_at))
                self.build_done.wait(args.status_period)

            self._clear_active_goal()
            return self._build_action_result(False, "rclpy shutdown", "", "", "")

        def on_pause(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
            if not self.control_lock.acquire(blocking=False):
                response.success = False
                response.message = "another mapping control operation is in progress"
                return response
            try:
                try:
                    self._check_pending_backend_calls()
                    current = session.status()
                    if current["state"] not in {"mapping", "paused"}:
                        raise RuntimeError("no active mapping task")
                    backends = [
                        (self.freedom_pause_client, "FreeDOM mapping"),
                        (self.point_lio_pause_client, "Point-LIO mapping"),
                    ]
                    if args.scan_context_node:
                        recorder = (self.scan_context_pause_client, "Scan Context mapping")
                        # Descriptor recording stops first and resumes last.
                        if request.data:
                            backends.insert(0, recorder)
                        else:
                            backends.append(recorder)
                    changed = []
                    try:
                        for client, name in backends:
                            changed.append((client, name))
                            self._call_set_bool(client, request.data,
                                ("pause " if request.data else "resume ") + name)
                    except Exception:
                        for client, name in reversed(changed):
                            try:
                                self._call_set_bool(client, current["state"] == "paused",
                                    "restore " + name + " pause state")
                            except Exception as rollback_error:
                                self.get_logger().error(f"mapping pause rollback failed: {rollback_error}")
                        raise
                    session.pause(request.data)
                    response.success = True
                    response.message = "paused" if request.data else "mapping"
                except Exception as exc:
                    session.last_error = str(exc)
                    response.success = False
                    response.message = str(exc)
                    self.get_logger().error(f"mapping pause failed: {exc}")
                self.publish_status()
                self.publish_live_map()
                return response
            finally:
                self.control_lock.release()

        def on_save(self, request: SaveMap.Request, response: SaveMap.Response) -> SaveMap.Response:
            if not self.control_lock.acquire(blocking=False):
                response.success = False
                response.message = "another mapping control operation is in progress"
                return response
            try:
                # 保存成功后唤醒 build action，让 action result 返回最终文件路径。
                try:
                    self._check_pending_backend_calls()
                    map_name = request.map_name.strip() or None
                    if map_name is not None:
                        sanitize_map_name(map_name)
                    result = session.save_with_cloud_snapshot(self._freeze_static_map, map_name)
                    try:
                        self._call_trigger(self.point_lio_cancel_client,
                            "finish Point-LIO mapping preprocessing")
                    except Exception as exc:
                        self.get_logger().error(f"map saved; Point-LIO cleanup failed: {exc}")
                    self._destroy_static_subscription()
                    # Publish the exact frozen projection before completing the action.
                    message = "map saved"
                    try:
                        self.publish_live_map(force=True)
                    except Exception as exc:
                        # The bundle is already complete. A display transport
                        # failure must not strand the Build action or lose its paths.
                        message += f"; final preview publication failed: {exc}"
                        self.get_logger().error(message)
                    response.success = True
                    response.message = message
                    response.map_pgm_path = str(result["map_pgm_path"])
                    response.map_yaml_path = str(result["map_yaml_path"])
                    response.map_pcd_path = str(result["relocalization_pcd_path"])
                    with self.build_lock:
                        self.completed_build_result = dict(result, message=message)
                        self.build_done.set()
                except Exception as exc:
                    session.last_error = str(exc)
                    response.success = False
                    response.message = str(exc)
                    response.map_pgm_path = ""
                    response.map_yaml_path = ""
                    response.map_pcd_path = ""
                    self.get_logger().error(f"mapping save failed: {exc}")
                    # A failed save must also finish the long-running BuildMap
                    # action. Otherwise goal_active remains true forever and the
                    # next mapping request is rejected as "build goal failed".
                    if session.status()["state"] == "error":
                        with self.build_lock:
                            self.completed_build_result = {
                                "success": False, "message": str(exc),
                                "map_pgm_path": "", "map_yaml_path": "",
                                "relocalization_pcd_path": "",
                            }
                            self.build_done.set()
                self.publish_status()
                if not response.success:
                    self.publish_live_map()
                return response
            finally:
                self.control_lock.release()

        def on_clear_terrain(
            self,
            request: ClearTerrain.Request,
            response: ClearTerrain.Response,
        ) -> ClearTerrain.Response:
            if not self.control_lock.acquire(blocking=False):
                response.success = False
                response.message = "another mapping control operation is in progress"
                return response
            try:
                try:
                    self._check_pending_backend_calls()
                    if session.status()["state"] not in {"mapping", "paused"}:
                        raise RuntimeError("no active mapping task")
                    if not math.isfinite(request.radius) or request.radius <= 0:
                        raise ValueError("clear radius must be finite and positive")
                    response.message = self._call_service(
                        self.freedom_clear_client, request, "clear FreeDOM static map")
                    clear_msg = Float32()
                    clear_msg.data = float(request.radius)
                    self.terrain_clear_pub.publish(clear_msg)
                    response.success = True
                except Exception as exc:
                    response.success = False
                    response.message = str(exc)
                    session.last_error = str(exc)
                    self.get_logger().error(f"mapping terrain clear failed: {exc}")
                self.publish_status()
                return response
            finally:
                self.control_lock.release()

        def publish_status(self) -> None:
            data = session.status()
            status_msg = MappingStatus()
            status_msg.header.stamp = self.get_clock().now().to_msg()
            status_msg.header.frame_id = "map"
            status_msg.state = str(data["state"])
            status_msg.current_map_name = str(data["current_map_name"])
            status_msg.resolution = float(data["resolution"])
            status_msg.width = int(data["width"])
            status_msg.height = int(data["height"])
            status_msg.last_error = str(data["last_error"])
            status_msg.session_id = str(data["session_id"])
            status_msg.base_map_id = str(data["base_map_id"])
            self.status_pub.publish(status_msg)
            # The status timer keeps reporting when cloud/map callbacks go silent.
            diagnostic = session.diagnostics.summary(data)
            if diagnostic is not None:
                self.get_logger().info(diagnostic)

        def publish_live_map(self, *, force: bool = False) -> None:
            with self.map_publish_lock:
                try:
                    # Publish the latest complete projection; release the latch after mapping.
                    snapshot = session.occupancy_grid_snapshot(
                        preview=False,
                        active_only=not force,
                    )
                    state = snapshot["state"]
                    if state in ("mapping", "paused", "saving") or (force and state == "saved"):
                        if self.map_pub is None:
                            self.map_pub = self.create_publisher(
                                OccupancyGrid, args.map_topic, self.map_qos)
                        msg = OccupancyGrid()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = "map"
                        msg.info.resolution = snapshot["resolution"]
                        msg.info.width = snapshot["width"]
                        msg.info.height = snapshot["height"]
                        msg.info.origin.position.x = snapshot["origin_x"]
                        msg.info.origin.position.y = snapshot["origin_y"]
                        msg.info.origin.orientation.w = 1.0
                        # Reuse these bytes for sampled diagnostics, never copy the map again.
                        payload = snapshot["cells"].tobytes()
                        # array('b') 直接吃 numpy int8 字节，绕过 36 万格的 Python 列表转换。
                        msg.data = array.array("b", payload)
                        self.map_pub.publish(msg)
                        if force and not self.map_pub.wait_for_all_acked(Duration(seconds=1.0)):
                            self.get_logger().warning("final map publication acknowledgment timed out")
                        session.diagnostics.published(
                            payload, snapshot,
                            f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}",
                        )
                    elif self.map_pub is not None:
                        self.destroy_publisher(self.map_pub)
                        self.map_pub = None
                except Exception as exc:
                    error = session.diagnostics.error("publish_errors", exc)
                    self.get_logger().error(f"[map_diag] stage=slam {error}")
                    raise

        def _call_trigger(
            self,
            client,
            action_name: str,
            timeout_sec: float = 10.0,
        ) -> str:
            return self._call_service(
                client,
                Trigger.Request(),
                action_name,
                timeout_sec=timeout_sec,
            )

        def _call_set_bool(
            self, client, value: bool, action_name: str, timeout_sec: float = 10.0,
        ) -> str:
            request = SetBool.Request()
            request.data = value
            return self._call_service(client, request, action_name, timeout_sec=timeout_sec)

        def _call_service(
            self,
            client,
            request,
            action_name: str,
            timeout_sec: float = 10.0,
        ) -> str:
            deadline = time.monotonic() + timeout_sec
            while rclpy.ok() and not client.wait_for_service(timeout_sec=0.1):
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"timeout waiting to {action_name}")

            future = client.call_async(request)
            result = self._wait_future(future, action_name, deadline)
            if not result.success:
                message = result.message or "service returned success=false"
                raise RuntimeError(f"failed to {action_name}: {message}")
            return result.message

        def _check_pending_backend_calls(self) -> None:
            # Timing out a client wait does not cancel the server's operation.
            # A new session must wait for every old RPC (including rollback) to
            # finish, otherwise a delayed cancel/save can affect its processor.
            self.pending_backend_calls = [
                future for future in self.pending_backend_calls if not future.done()
            ]
            if self.pending_backend_calls:
                raise RuntimeError("a previous mapping backend request is still running; retry after it completes")

        def _wait_future(self, future, action_name: str, deadline: float):
            while rclpy.ok() and not future.done():
                if time.monotonic() >= deadline:
                    self.pending_backend_calls.append(future)
                    raise RuntimeError(f"timeout trying to {action_name}")
                time.sleep(0.02)
            if not future.done():
                raise RuntimeError(f"ROS shutdown while trying to {action_name}")
            result = future.result()
            if result is None:
                raise RuntimeError(f"failed to {action_name}: empty response")
            return result

        def _build_feedback(self, started_at: float) -> BuildMap.Feedback:
            data = session.status()
            feedback = BuildMap.Feedback()
            feedback.state = str(data["state"])
            feedback.cells_known = int(data["cells_known"])
            feedback.elapsed_sec = float(time.monotonic() - started_at)
            feedback.resolution = float(data["resolution"])
            feedback.width = int(data["width"])
            feedback.height = int(data["height"])
            return feedback

        def _build_action_result(
            self,
            success: bool,
            message: str,
            pgm_path: str,
            yaml_path: str,
            pcd_path: str,
        ) -> BuildMap.Result:
            result = BuildMap.Result()
            result.success = success
            result.message = message
            result.map_pgm_path = pgm_path
            result.map_yaml_path = yaml_path
            result.map_pcd_path = pcd_path
            return result

        def _clear_active_goal(self) -> None:
            with self.build_lock:
                self.goal_active = False
                self.active_goal_handle = None
                self.completed_build_result = None
                self.build_done.clear()

    rclpy.init()
    node = MappingControlNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        best_effort_ros_cleanup(executor, node, rclpy)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    # 这些参数也会由 launch 文件透传，便于现场按地图范围和高度带调参。
    root = indoor_slam_root()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freedom-node", default="/freedom_mapping")
    parser.add_argument("--scan-context-node", default="",
                        help="Enable required SC recording with this node; launch supplies it")
    parser.add_argument("--odometry-topic", default="/aft_mapped_to_init")
    parser.add_argument(
        "--robot-frame",
        default="base_link",
        help="REP-103 robot frame used for App pose and terrain clear center",
    )
    parser.add_argument("--map-topic", default="/map",
                        help="建图期间实时占用栅格的发布话题 (latched, 1Hz)")
    parser.add_argument("--output-dir", default=root / "data" / "maps", type=Path)
    parser.add_argument("--resolution", default=0.05, type=float)
    parser.add_argument("--size-x", default=100.0, type=float)
    parser.add_argument("--size-y", default=100.0, type=float)
    parser.add_argument("--origin-x", default=-50.0, type=float)
    parser.add_argument("--origin-y", default=-50.0, type=float)
    parser.add_argument("--occupied-z-min", default=-0.8, type=float)
    parser.add_argument("--occupied-z-max", default=0.3, type=float)
    parser.add_argument("--free-z-min", default=-1.30, type=float)
    parser.add_argument("--free-z-max", default=-0.35, type=float)
    parser.add_argument("--ground-reference-z", default=-1.30, type=float,
                        help="Supported local floors are normalized to this Z before height filtering")
    parser.add_argument("--ground-cell-size", default=0.5, type=float,
                        help="Local floor sampling cell size in metres (effective minimum 0.5)")
    parser.add_argument("--occupied-dilation", default=0, type=int)
    parser.add_argument("--occupied-closing-iterations", default=1, type=int)
    parser.add_argument("--occupied-despeckle-neighbors", default=1, type=int)
    parser.add_argument("--grid-expansion-padding", default=5.0, type=float)
    parser.add_argument("--max-grid-expansion-per-frame", default=40.0, type=float)
    parser.add_argument("--max-live-grid-cells", default=4_000_000, type=int)
    parser.add_argument("--status-period", default=1.0, type=float)
    parser.add_argument("--map-period", default=0.5, type=float)
    parser.add_argument(
        "--pcd-input-path",
        default=root / "data" / "PCD" / "scans.pcd",
        type=Path,
    )
    parser.add_argument("--map-store-root", default="/var/lib/bxi/maps", type=Path)
    parser.add_argument("--save-timeout-sec", type=float, default=105.0)
    # ROS2 launch 会自动追加 --ros-args/-r 等参数；这里忽略未知参数，留给 rclpy 处理。
    args, _ = parser.parse_known_args(argv)
    return args


def main() -> None:
    args = parse_args()
    # Session state is shared by action/service and static snapshot callbacks.
    session = MappingSession(
        MappingConfig(
            output_dir=args.output_dir,
            resolution=args.resolution,
            size_x=args.size_x,
            size_y=args.size_y,
            origin_x=args.origin_x,
            origin_y=args.origin_y,
            occupied_z_min=args.occupied_z_min,
            occupied_z_max=args.occupied_z_max,
            free_z_min=args.free_z_min,
            free_z_max=args.free_z_max,
            ground_reference_z=args.ground_reference_z,
            ground_cell_size=args.ground_cell_size,
            occupied_dilation=args.occupied_dilation,
            occupied_closing_iterations=args.occupied_closing_iterations,
            occupied_despeckle_neighbors=args.occupied_despeckle_neighbors,
            grid_expansion_padding=args.grid_expansion_padding,
            max_grid_expansion_per_frame=args.max_grid_expansion_per_frame,
            max_live_grid_cells=args.max_live_grid_cells,
            pcd_input_path=args.pcd_input_path,
            map_store_root=args.map_store_root,
            save_timeout_sec=args.save_timeout_sec,
            scan_context_required=bool(args.scan_context_node),
        )
    )
    run_ros(args, session)


if __name__ == "__main__":
    main()
