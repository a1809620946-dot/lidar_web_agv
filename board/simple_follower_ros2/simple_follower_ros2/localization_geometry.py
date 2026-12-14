"""Read-only, local scan matching for a stationary vehicle.

The search is diagnostic.  It cannot distinguish global aliases and never
publishes a pose.  Inputs are the map-frame endpoints of a TF-paired scan and
the base origin in the same frame, in metres.
"""

import math

import numpy as np


MIN_POINTS = 24
MAX_POINTS = 160
DISTANCE_CAP_M = 0.24


def _hypotheses(steps, metres, degrees):
    offsets = np.arange(-steps, steps + 1)
    return np.array(np.meshgrid(
        offsets * metres, offsets * metres, offsets * degrees)).reshape(3, -1).T


_COARSE = _hypotheses(3, .04, 1.)
_FINE = _hypotheses(1, .02, .5)


def _surface_distance(cells, resolution):
    """Truncated Euclidean distance to occupied pixels adjoining free space."""
    free = cells == 0
    adjacent = np.zeros_like(free)
    adjacent[1:] |= free[:-1]
    adjacent[:-1] |= free[1:]
    adjacent[:, 1:] |= free[:, :-1]
    adjacent[:, :-1] |= free[:, 1:]
    surface = (cells == 100) & adjacent
    # Separable min of squared distances, bounded by the sensor likelihood
    # radius. Only the local crop is processed, even for very large maps.
    squared = np.full(cells.shape, (DISTANCE_CAP_M / resolution) ** 2, np.float32)
    squared[surface] = 0.
    for _ in range(2):
        source = squared.copy()
        for delta in range(1, math.ceil(DISTANCE_CAP_M / resolution)):
            cost = delta * delta
            np.minimum(squared[delta:], source[:-delta] + cost, out=squared[delta:])
            np.minimum(squared[:-delta], source[delta:] + cost, out=squared[:-delta])
        squared = squared.T
    return np.sqrt(squared) * resolution


def _feature_ratio(points):
    """Measure direction diversity using local line fits at matched endpoints.

    Double angles make parallel walls equivalent. Their mean length approaches
    one in a corridor and zero for equally represented orthogonal surfaces.
    """
    if len(points) < MIN_POINTS:
        return 0.
    dx = points[:, None, 0] - points[:, 0]
    dy = points[:, None, 1] - points[:, 1]
    neighbours = dx * dx + dy * dy < .30 ** 2
    count = neighbours.sum(axis=1)
    dx = np.where(neighbours, dx, 0.)
    dy = np.where(neighbours, dy, 0.)
    sx, sy = dx.sum(axis=1), dy.sum(axis=1)
    xx = (dx * dx).sum(axis=1) - sx * sx / count
    yy = (dy * dy).sum(axis=1) - sy * sy / count
    xy = (dx * dy).sum(axis=1) - sx * sy / count
    magnitude = np.hypot(xx - yy, 2 * xy)
    line = (count >= 3) & (xx + yy > .04 ** 2 * count) & (magnitude > .75 * (xx + yy))
    if line.sum() < max(16, len(points) // 3):
        return 0.
    cosine = (xx[line] - yy[line]) / magnitude[line]
    sine = 2 * xy[line] / magnitude[line]
    return max(0., 1. - math.hypot(cosine.mean(), sine.mean()))


class LocalizationGeometry:
    """Reuse one instance per immutable map revision in the diagnostics worker."""

    def __init__(self, grid):
        self.resolution = grid.resolution
        self.origin = np.array([grid.origin_x, grid.origin_y])
        self.cosine = math.cos(grid.origin_yaw)
        self.sine = math.sin(grid.origin_yaw)
        # PGM row 0 is the top. All calculations below use increasing grid y.
        self.cells = np.asarray(grid.cells, dtype=np.int8).reshape(
            grid.height, grid.width)[::-1]

    def _grid_xy(self, xy):
        x, y = xy[..., 0], xy[..., 1]
        return np.stack((self.cosine * x + self.sine * y,
                         self.cosine * y - self.sine * x), axis=-1)

    def evaluate(self, points, base_xy):
        result = dict(
            sufficient=False, reason='', point_count=0, known_ratio=None,
            match_ratio=None, residual_m=None, feature_ratio=None,
            best_dx_m=None, best_dy_m=None, best_yaw_deg=None,
            gain=None, confidence=0.)
        base = np.asarray(base_xy, dtype=float)
        cloud = np.asarray(points, dtype=float)
        if (base.shape != (2,) or not np.isfinite(base).all()
                or cloud.ndim != 2 or cloud.shape[1] != 2):
            return dict(result, reason='缺少有效车体位姿或激光点')
        resolution = self.resolution
        if not .01 <= resolution <= .10:
            return dict(result, reason='地图分辨率超出局部匹配范围')
        cloud = cloud[np.isfinite(cloud).all(axis=1)] - base
        ranges = np.hypot(cloud[:, 0], cloud[:, 1])
        cloud = cloud[(ranges >= .20) & (ranges <= min(8., 320 * resolution))]
        # Repeating a handful of returns over many frames cannot add geometry.
        _, unique = np.unique(np.rint(cloud / .02), axis=0, return_index=True)
        indices = np.sort(unique)
        if len(indices) > MAX_POINTS:
            indices = indices[np.linspace(0, len(indices) - 1, MAX_POINTS, dtype=int)]
        cloud = cloud[indices]
        result['point_count'] = len(cloud)
        if len(cloud) < MIN_POINTS:
            return dict(result, reason='有效激光点过少')

        center = self._grid_xy(base - self.origin) / resolution
        height, width = self.cells.shape
        if not (0 <= center[0] < width and 0 <= center[1] < height):
            return dict(result, reason='车体位置超出当前地图')
        if self.cells[int(center[1]), int(center[0])] != 0:
            return dict(result, reason='车体位置落在未知区或已占用栅格')
        radius = math.ceil((np.hypot(*cloud.T).max() + .5) / resolution)
        left, bottom = np.maximum(0, center.astype(int) - radius)
        cells = self.cells[bottom:bottom + 2 * radius + 1, left:left + 2 * radius + 1]
        distance = _surface_distance(cells, resolution)
        center -= (left, bottom)
        relative = self._grid_xy(cloud) / resolution
        sigma = max(.045, resolution)
        tolerance = max(.05, 1.25 * resolution)

        def compare(candidates):
            angles = np.radians(candidates[:, 2:3])
            cosine, sine = np.cos(angles), np.sin(angles)
            shifts = self._grid_xy(candidates[:, :2]) / resolution + center - .5
            x = shifts[:, 0:1] + cosine * relative[:, 0] - sine * relative[:, 1]
            y = shifts[:, 1:2] + sine * relative[:, 0] + cosine * relative[:, 1]
            # Bilinear lookup at pixel centres avoids snapping the offset to
            # whole cells (typically 5 cm on the production maps).
            rows, cols = cells.shape
            inside = (x >= 0) & (x <= cols - 1) & (y >= 0) & (y <= rows - 1)
            x = x.clip(0, cols - 1)
            y = y.clip(0, rows - 1)
            col, row = x.astype(int), y.astype(int)
            right, top = np.minimum(col + 1, cols - 1), np.minimum(row + 1, rows - 1)
            tx, ty = x - col, y - row
            low = distance[row, col] * (1 - tx) + distance[row, right] * tx
            high = distance[top, col] * (1 - tx) + distance[top, right] * tx
            errors = low * (1 - ty) + high * ty
            known = inside & (cells[np.rint(y).astype(int), np.rint(x).astype(int)] >= 0)
            errors[~known] = DISTANCE_CAP_M
            scores = np.exp(-.5 * (errors / sigma) ** 2).mean(axis=1)
            return scores, errors, known

        scores, errors, known = compare(_COARSE)
        current = len(_COARSE) // 2
        result.update(
            known_ratio=round(float(known[current].mean()), 4),
            match_ratio=round(float((errors[current] <= tolerance).mean()), 4))
        if result['known_ratio'] < .50:
            return dict(result, reason='激光点多在未知区域或地图之外')
        result['residual_m'] = round(float(np.median(errors[current, known[current]])), 4)

        def separate_from(candidates, pose):
            delta = candidates - pose
            return (np.hypot(*delta[:, :2].T) >= .075) | (np.abs(delta[:, 2]) >= 2.)

        # Refine both peaks. Otherwise an alternative 10 cm from the winner
        # falls halfway between 4 cm samples and looks artificially worse.
        peak = _COARSE[scores.argmax()]
        rival = _COARSE[np.where(separate_from(_COARSE, peak), scores, -1.).argmax()]
        fine = np.vstack((peak + _FINE, rival + _FINE)).clip(-_COARSE[-1], _COARSE[-1])
        refined, refined_errors, _ = compare(fine)
        winner = refined.argmax()
        best = fine[winner]
        matched = refined_errors[winner] <= tolerance
        if matched.mean() < .50 or matched.sum() < MIN_POINTS:
            return dict(result, reason='固定结构匹配过少，请检查遮挡或重新定位')
        diversity = _feature_ratio(cloud[matched])
        result['feature_ratio'] = round(diversity, 4)
        if diversity < .15:
            return dict(result, reason='可辨认的墙面方向不足，单墙或平行墙无法约束位置')

        runner_up = max(scores[separate_from(_COARSE, best)].max(),
                        refined[separate_from(fine, best)].max(initial=-1.))
        margin = float(refined[winner] - runner_up)
        if margin < .015:
            # The current surface fit remains measurable even when the
            # correction is not identifiable. Never publish a winning pose.
            return dict(result, ambiguous=True,
                        gain=round(float(refined[winner] - scores[current]), 4),
                        reason='附近有多组相似匹配，仅供贴合参考，请核对点云')
        confidence = min(1., margin / .08, diversity / .4, float(matched.mean()))
        return dict(
            result, sufficient=True,
            best_dx_m=round(float(best[0]), 3), best_dy_m=round(float(best[1]), 3),
            best_yaw_deg=float(best[2]),
            gain=round(float(refined[winner] - scores[current]), 4),
            confidence=round(confidence, 4))
