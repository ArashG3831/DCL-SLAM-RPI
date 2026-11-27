"""Small, offline/live helper for validating an accepted map-to-map transform.

The fit is an independent occupancy-grid check, not ground truth. It uses a
bounded local search around the accepted SE(2) transform and symmetric nearest
occupied-cell distances, capped so non-overlapping map edges do not dominate.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np


_DISTANCE_CAP_M = 0.30
_MIN_OCCUPIED_POINTS = 32


def _geometry_values(geometry: dict[str, Any]) -> tuple[float, float, float, float]:
    resolution = float(geometry["resolution"])
    if "origin_x" in geometry:
        x, y = float(geometry["origin_x"]), float(geometry["origin_y"])
        yaw = float(geometry.get("origin_yaw", 0.0))
    else:
        origin = geometry["origin"]
        position = origin.get("position", origin)
        x, y = float(position["x"]), float(position["y"])
        orientation = origin.get("orientation", {})
        z, w = float(orientation.get("z", 0.0)), float(orientation.get("w", 1.0))
        yaw = math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("map resolution must be positive and finite")
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError("map origin must be finite")
    return x, y, yaw, resolution


def _occupied_world_points(
    occupancy: Any, geometry: dict[str, Any], threshold: int
) -> np.ndarray:
    grid = np.asarray(occupancy, dtype=np.int16)
    if grid.ndim != 2:
        raise ValueError("occupancy map must be a 2D grid")
    ox, oy, yaw, resolution = _geometry_values(geometry)
    rows, cols = np.nonzero(grid >= threshold)
    local = np.column_stack(((cols + 0.5) * resolution, (rows + 0.5) * resolution))
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array(((c, -s), (s, c)), dtype=np.float64)
    return local @ rotation.T + np.array((ox, oy), dtype=np.float64)


def _wrapped(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _metrics(source_points, target_points, source_tree, target_tree, transform, resolution):
    x, y, yaw = map(float, transform)
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array(((c, -s), (s, c)), dtype=np.float64)
    offset = np.array((x, y), dtype=np.float64)
    warped_source = source_points @ rotation.T + offset
    warped_target = (target_points - offset) @ rotation
    forward = target_tree.query(warped_source, k=1)[0]
    reverse = source_tree.query(warped_target, k=1)[0]
    all_distances = np.concatenate((forward, reverse))
    clipped_mean = float(np.minimum(all_distances, _DISTANCE_CAP_M).mean())
    return {
        "symmetric_median_wall_distance_m": float(
            (np.median(forward) + np.median(reverse)) / 2.0),
        "symmetric_p90_wall_distance_m": float(
            (np.quantile(forward, 0.90) + np.quantile(reverse, 0.90)) / 2.0),
        "symmetric_capped_mean_wall_distance_m": clipped_mean,
        "within_one_cell_percent": float(
            (np.mean(forward <= resolution) + np.mean(reverse <= resolution)) * 50.0),
        "within_two_cells_percent": float(
            (np.mean(forward <= 2.0 * resolution) +
             np.mean(reverse <= 2.0 * resolution)) * 50.0),
    }


def estimate_occupancy_map_alignment(
    source_grid: Any,
    source_geometry: dict[str, Any],
    target_grid: Any,
    target_geometry: dict[str, Any],
    accepted_source_to_target: tuple[float, float, float] | list[float],
    *,
    occupied_threshold: int = 65,
    max_translation_window_m: float = 0.50,
    max_yaw_window_deg: float = 15.0,
) -> dict[str, Any]:
    """Fit occupied map cells locally around an accepted source->target pose."""
    try:
        from scipy.optimize import least_squares
        from scipy.spatial import cKDTree
    except ImportError as exc:
        return {"status": "unavailable", "reason": f"SciPy unavailable: {exc}"}
    try:
        source_resolution = _geometry_values(source_geometry)[3]
        target_resolution = _geometry_values(target_geometry)[3]
        if abs(source_resolution - target_resolution) > 1e-6:
            return {"status": "unavailable", "reason": "map resolutions differ"}
        resolution = max(source_resolution, target_resolution)
        source_points = _occupied_world_points(
            source_grid, source_geometry, occupied_threshold)
        target_points = _occupied_world_points(
            target_grid, target_geometry, occupied_threshold)
        if (len(source_points) < _MIN_OCCUPIED_POINTS or
                len(target_points) < _MIN_OCCUPIED_POINTS):
            return {
                "status": "unavailable",
                "reason": "too few occupied cells for map-only alignment",
                "source_occupied_points": int(len(source_points)),
                "target_occupied_points": int(len(target_points)),
            }
        accepted = np.asarray(accepted_source_to_target, dtype=np.float64)
        if accepted.shape != (3,) or not np.isfinite(accepted).all():
            return {"status": "unavailable", "reason": "accepted transform is invalid"}

        source_tree = cKDTree(source_points)
        target_tree = cKDTree(target_points)

        def residual(parameters):
            x, y, yaw = parameters
            c, s = math.cos(yaw), math.sin(yaw)
            rotation = np.array(((c, -s), (s, c)), dtype=np.float64)
            offset = np.array((x, y), dtype=np.float64)
            source_in_target = source_points @ rotation.T + offset
            target_in_source = (target_points - offset) @ rotation
            forward = target_tree.query(source_in_target, k=1)[0]
            reverse = source_tree.query(target_in_source, k=1)[0]
            return np.minimum(
                np.concatenate((forward, reverse)), _DISTANCE_CAP_M)

        yaw_window = math.radians(float(max_yaw_window_deg))
        translation_window = float(max_translation_window_m)
        lower = accepted + np.array((-translation_window, -translation_window, -yaw_window))
        upper = accepted + np.array((translation_window, translation_window, yaw_window))
        starts = (
            accepted,
            accepted + np.array((0.05, -0.05, math.radians(1.0))),
            accepted + np.array((-0.10, 0.10, math.radians(-2.0))),
            accepted + np.array((0.20, -0.20, math.radians(3.0))),
        )
        fits = []
        for initial in starts:
            initial = np.minimum(np.maximum(initial, lower + 1e-9), upper - 1e-9)
            fit = least_squares(
                residual, initial, bounds=(lower, upper), loss="soft_l1",
                f_scale=0.05, max_nfev=100, xtol=1e-9, ftol=1e-9, gtol=1e-9)
            values = residual(fit.x)
            fits.append((float(np.mean(values * values)), fit.x))
        _, best = min(fits, key=lambda item: item[0])
        best = np.asarray(best, dtype=np.float64)
        accepted_metrics = _metrics(
            source_points, target_points, source_tree, target_tree, accepted, resolution)
        best_metrics = _metrics(
            source_points, target_points, source_tree, target_tree, best, resolution)
        delta = (
            float(best[0] - accepted[0]),
            float(best[1] - accepted[1]),
            _wrapped(float(best[2] - accepted[2])),
        )
        return {
            "status": "estimated",
            "method": "symmetric_all_occupied_cell_chamfer_local_fit_v2",
            "occupied_threshold": int(occupied_threshold),
            "map_resolution_m": float(resolution),
            "search_window_translation_m": translation_window,
            "search_window_yaw_deg": float(max_yaw_window_deg),
            "source_occupied_points": int(len(source_points)),
            "target_occupied_points": int(len(target_points)),
            "source_grid_cells": int(np.asarray(source_grid).size),
            "target_grid_cells": int(np.asarray(target_grid).size),
            "accepted_source_to_target": [float(v) for v in accepted],
            "best_fit_source_to_target": [float(v) for v in best],
            "delta_source_to_target": [float(v) for v in delta],
            "translation_delta_m": float(math.hypot(delta[0], delta[1])),
            "yaw_delta_deg": float(math.degrees(delta[2])),
            "accepted_metrics": accepted_metrics,
            "best_fit_metrics": best_metrics,
        }
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        return {"status": "unavailable", "reason": f"invalid map input: {exc}"}
