"""
Collision management abstraction.

This module isolates collision checking from:
- Planning
- State spaces
- Timing

This mirrors real systems where collision checking is a service,
not a planner responsibility.
"""

import math
from abc import ABC, abstractmethod
from typing import List, Optional

import numpy as np

from core.robot_model import RobotModel


class CollisionShape(ABC):
    """Abstract base class for collision shapes."""

    @abstractmethod
    def check_point(self, point: np.ndarray) -> bool:
        """Check if a point is inside the shape."""
        pass

    @abstractmethod
    def get_type(self) -> str:
        """Return the type of shape."""
        pass


class Box(CollisionShape):
    """Axis-aligned box collision shape."""

    def __init__(self, center: np.ndarray, size: np.ndarray):
        """
        Initialize box.

        Args:
            center: Center position (3,)
            size: Size along each axis (3,)
        """
        self.center = np.array(center, dtype=float)
        self.size = np.array(size, dtype=float)
        self.min_corner = self.center - self.size / 2.0
        self.max_corner = self.center + self.size / 2.0
        self._mn0 = float(self.min_corner[0])
        self._mn1 = float(self.min_corner[1])
        self._mn2 = float(self.min_corner[2])
        self._mx0 = float(self.max_corner[0])
        self._mx1 = float(self.max_corner[1])
        self._mx2 = float(self.max_corner[2])

    def check_point(self, point: np.ndarray) -> bool:
        """Check if point is inside box."""
        return (
            self._mn0 <= float(point[0]) <= self._mx0
            and self._mn1 <= float(point[1]) <= self._mx1
            and self._mn2 <= float(point[2]) <= self._mx2
        )

    def check_capsule(self, p1: np.ndarray, p2: np.ndarray, radius: float) -> bool:
        """Check if a capsule (segment p1→p2 with given radius) intersects this box."""
        return self._check_capsule_coords(
            float(p1[0]), float(p1[1]), float(p1[2]),
            float(p2[0]), float(p2[1]), float(p2[2]),
            radius,
        )

    def _check_capsule_coords(
        self,
        x1: float,
        y1: float,
        z1: float,
        x2: float,
        y2: float,
        z2: float,
        radius: float,
    ) -> bool:
        """Fast scalar capsule check against this AABB using unpacked float coordinates."""
        if (x1 < self._mn0 - radius and x2 < self._mn0 - radius) or (
            x1 > self._mx0 + radius and x2 > self._mx0 + radius
        ):
            return False
        if (y1 < self._mn1 - radius and y2 < self._mn1 - radius) or (
            y1 > self._mx1 + radius and x2 > self._mx1 + radius
        ):
            return False
        if (z1 < self._mn2 - radius and z2 < self._mn2 - radius) or (
            z1 > self._mx2 + radius and z2 > self._mx2 + radius
        ):
            return False
        return self._segment_box_dist_sq_coords(x1, y1, z1, x2, y2, z2) <= radius * radius

    def _segment_box_distance_squared(self, p1: np.ndarray, p2: np.ndarray) -> float:
        """Exact squared distance from line segment p1→p2 to this axis-aligned box."""
        return self._segment_box_dist_sq_coords(
            float(p1[0]), float(p1[1]), float(p1[2]),
            float(p2[0]), float(p2[1]), float(p2[2]),
        )

    def _segment_box_dist_sq_coords(
        self,
        x1: float,
        y1: float,
        z1: float,
        x2: float,
        y2: float,
        z2: float,
    ) -> float:
        """Exact squared distance from segment (x1,y1,z1)→(x2,y2,z2) to this AABB."""
        dx = x2 - x1
        dy = y2 - y1
        dz = z2 - z1
        mn0, mn1, mn2 = self._mn0, self._mn1, self._mn2
        mx0, mx1, mx2 = self._mx0, self._mx1, self._mx2

        # Collect parameter breakpoints where the segment crosses any AABB slab boundary;
        # between adjacent breakpoints the squared distance is a single smooth quadratic.
        ts = [0.0, 1.0]
        if dx != 0.0:
            inv = 1.0 / dx
            t = (mn0 - x1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
            t = (mx0 - x1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
        if dy != 0.0:
            inv = 1.0 / dy
            t = (mn1 - y1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
            t = (mx1 - y1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
        if dz != 0.0:
            inv = 1.0 / dz
            t = (mn2 - z1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
            t = (mx2 - z1) * inv
            if 0.0 < t < 1.0:
                ts.append(t)
        if len(ts) > 2:
            ts.sort()

        ex = mn0 - x1 if x1 < mn0 else (x1 - mx0 if x1 > mx0 else 0.0)
        ey = mn1 - y1 if y1 < mn1 else (y1 - mx1 if y1 > mx1 else 0.0)
        ez = mn2 - z1 if z1 < mn2 else (z1 - mx2 if z1 > mx2 else 0.0)
        best = ex * ex + ey * ey + ez * ez
        if best == 0.0:
            return 0.0

        for i in range(len(ts) - 1):
            a = ts[i]
            b = ts[i + 1]
            if b - a <= 1e-15:
                continue
            tm = 0.5 * (a + b)
            px = x1 + tm * dx
            py = y1 + tm * dy
            pz = z1 + tm * dz
            num = 0.0
            den = 0.0
            if px < mn0:
                num += (x1 - mn0) * dx
                den += dx * dx
            elif px > mx0:
                num += (x1 - mx0) * dx
                den += dx * dx
            if py < mn1:
                num += (y1 - mn1) * dy
                den += dy * dy
            elif py > mx1:
                num += (y1 - mx1) * dy
                den += dy * dy
            if pz < mn2:
                num += (z1 - mn2) * dz
                den += dz * dz
            elif pz > mx2:
                num += (z1 - mx2) * dz
                den += dz * dz
            if den > 0.0:
                t_star = -num / den
                if a <= t_star <= b:
                    # f(t) is convex on [0, 1]; a stationary point is the global minimum.
                    qx = x1 + t_star * dx
                    qy = y1 + t_star * dy
                    qz = z1 + t_star * dz
                    ex = mn0 - qx if qx < mn0 else (qx - mx0 if qx > mx0 else 0.0)
                    ey = mn1 - qy if qy < mn1 else (qy - mx1 if qy > mx1 else 0.0)
                    ez = mn2 - qz if qz < mn2 else (qz - mx2 if qz > mx2 else 0.0)
                    return ex * ex + ey * ey + ez * ez
            qx = x1 + b * dx
            qy = y1 + b * dy
            qz = z1 + b * dz
            ex = mn0 - qx if qx < mn0 else (qx - mx0 if qx > mx0 else 0.0)
            ey = mn1 - qy if qy < mn1 else (qy - mx1 if qy > mx1 else 0.0)
            ez = mn2 - qz if qz < mn2 else (qz - mx2 if qz > mx2 else 0.0)
            d = ex * ex + ey * ey + ez * ez
            if d < best:
                best = d
                if best == 0.0:
                    return 0.0
        return best

    def get_type(self) -> str:
        return "box"


class Sphere(CollisionShape):
    """Sphere collision shape."""

    def __init__(self, center: np.ndarray, radius: float):
        """
        Initialize sphere.

        Args:
            center: Center position (3,)
            radius: Sphere radius
        """
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)
        self._cx = float(self.center[0])
        self._cy = float(self.center[1])
        self._cz = float(self.center[2])

    def check_point(self, point: np.ndarray) -> bool:
        """Check if point is inside sphere."""
        ex = float(point[0]) - self._cx
        ey = float(point[1]) - self._cy
        ez = float(point[2]) - self._cz
        return ex * ex + ey * ey + ez * ez <= self.radius * self.radius

    def check_capsule(self, p1: np.ndarray, p2: np.ndarray, capsule_radius: float) -> bool:
        """Check if a capsule intersects this sphere."""
        return self._check_capsule_coords(
            float(p1[0]), float(p1[1]), float(p1[2]),
            float(p2[0]), float(p2[1]), float(p2[2]),
            capsule_radius,
        )

    def _check_capsule_coords(
        self,
        x1: float,
        y1: float,
        z1: float,
        x2: float,
        y2: float,
        z2: float,
        capsule_radius: float,
    ) -> bool:
        """Fast scalar capsule check against this sphere using unpacked float coordinates."""
        dx = x2 - x1
        dy = y2 - y1
        dz = z2 - z1
        seg_len_sq = dx * dx + dy * dy + dz * dz
        if seg_len_sq <= 1e-20:
            ex = x1 - self._cx
            ey = y1 - self._cy
            ez = z1 - self._cz
        else:
            t = ((self._cx - x1) * dx + (self._cy - y1) * dy + (self._cz - z1) * dz) / seg_len_sq
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            ex = x1 + t * dx - self._cx
            ey = y1 + t * dy - self._cy
            ez = z1 + t * dz - self._cz
        r_sum = self.radius + capsule_radius
        return ex * ex + ey * ey + ez * ez <= r_sum * r_sum

    def _closest_point_on_segment(self, p1: np.ndarray, p2: np.ndarray, point: np.ndarray) -> np.ndarray:
        """Return the closest point on segment p1→p2 to the given point."""
        seg = p2 - p1
        seg_len_sq = float(np.dot(seg, seg))
        if seg_len_sq < 1e-10:
            return p1.copy()
        t = float(np.dot(point - p1, seg)) / seg_len_sq
        t = max(0.0, min(1.0, t))
        return p1 + t * seg

    def get_type(self) -> str:
        return "sphere"


class Cylinder(CollisionShape):
    """Cylinder collision shape (axis-aligned along Z)."""

    def __init__(self, center: np.ndarray, radius: float, height: float):
        """
        Initialize cylinder.

        Args:
            center: Center position (3,)
            radius: Cylinder radius
            height: Cylinder height (along Z axis)
        """
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)
        self.height = float(height)
        self.z_min = float(self.center[2] - self.height / 2.0)
        self.z_max = float(self.center[2] + self.height / 2.0)
        self._cx = float(self.center[0])
        self._cy = float(self.center[1])

    def check_point(self, point: np.ndarray) -> bool:
        """Check if point is inside cylinder."""
        pz = float(point[2])
        if not (self.z_min <= pz <= self.z_max):
            return False
        dx = float(point[0]) - self._cx
        dy = float(point[1]) - self._cy
        return dx * dx + dy * dy <= self.radius * self.radius

    def _segment_cylinder_distance_squared(self, p1: np.ndarray, p2: np.ndarray) -> float:
        """Exact squared distance from line segment p1→p2 to this solid Z-aligned cylinder."""
        return self._segment_cylinder_dist_sq_coords(
            float(p1[0]), float(p1[1]), float(p1[2]),
            float(p2[0]), float(p2[1]), float(p2[2]),
        )

    def _segment_cylinder_dist_sq_coords(
        self,
        px1: float,
        py1: float,
        z1: float,
        px2: float,
        py2: float,
        z2: float,
    ) -> float:
        """Exact squared distance from segment (px1,py1,z1)→(px2,py2,z2) to this Z cylinder."""
        x1 = px1 - self._cx
        y1 = py1 - self._cy
        dx = px2 - px1
        dy = py2 - py1
        dz = z2 - z1
        R = self.radius
        z_min = self.z_min
        z_max = self.z_max

        a_xy = dx * dx + dy * dy
        b_xy = x1 * dx + y1 * dy
        c_xy = x1 * x1 + y1 * y1

        # Quick check: segment overlap with [z_min, z_max] (zero Z error)
        if dz == 0.0:
            tz0, tz1 = (0.0, 1.0) if (z_min <= z1 <= z_max) else (1.0, 0.0)
        else:
            t_a = (z_min - z1) / dz
            t_b = (z_max - z1) / dz
            if t_a > t_b:
                t_a, t_b = t_b, t_a
            tz0 = 0.0 if t_a < 0.0 else t_a
            tz1 = 1.0 if t_b > 1.0 else t_b
        if tz0 <= tz1:
            t_rad = 0.0 if a_xy == 0.0 else -b_xy / a_xy
            if t_rad < tz0:
                t_rad = tz0
            elif t_rad > tz1:
                t_rad = tz1
            if c_xy + 2.0 * b_xy * t_rad + a_xy * t_rad * t_rad <= R * R:
                return 0.0

        # Degenerate vertical segment (a_xy == 0)
        if a_xy == 0.0:
            r = math.sqrt(c_xy)
            dr = r - R if r > R else 0.0
            z_lo = z1 if dz >= 0.0 else z1 + dz
            z_hi = z1 + dz if dz >= 0.0 else z1
            ez = z_min - z_hi if z_hi < z_min else (z_lo - z_max if z_lo > z_max else 0.0)
            return dr * dr + ez * ez

        # Degenerate horizontal segment (dz == 0)
        if dz == 0.0:
            t_rad = -b_xy / a_xy
            if t_rad < 0.0:
                t_rad = 0.0
            elif t_rad > 1.0:
                t_rad = 1.0
            r_sq = c_xy + 2.0 * b_xy * t_rad + a_xy * t_rad * t_rad
            r = math.sqrt(r_sq) if r_sq > 0.0 else 0.0
            dr = r - R if r > R else 0.0
            ez = z_min - z1 if z1 < z_min else (z1 - z_max if z1 > z_max else 0.0)
            return dr * dr + ez * ez

        def _dist_sq_at(t: float) -> float:
            r_sq = c_xy + 2.0 * b_xy * t + a_xy * t * t
            r = math.sqrt(r_sq) if r_sq > 0.0 else 0.0
            dr = r - R if r > R else 0.0
            z = z1 + t * dz
            ez = z_min - z if z < z_min else (z - z_max if z > z_max else 0.0)
            return dr * dr + ez * ez

        # Breakpoints partition [0, 1] into smooth convex pieces
        ts = [0.0, 1.0]
        t_z0 = (z_min - z1) / dz
        if 0.0 < t_z0 < 1.0:
            ts.append(t_z0)
        t_z1 = (z_max - z1) / dz
        if 0.0 < t_z1 < 1.0:
            ts.append(t_z1)
        disc = b_xy * b_xy - a_xy * (c_xy - R * R)
        if disc > 0.0:
            sq = math.sqrt(disc)
            tr1 = (-b_xy - sq) / a_xy
            if 0.0 < tr1 < 1.0:
                ts.append(tr1)
            tr2 = (-b_xy + sq) / a_xy
            if 0.0 < tr2 < 1.0:
                ts.append(tr2)
        ts.sort()

        best = _dist_sq_at(0.0)
        for t in ts[1:]:
            d = _dist_sq_at(t)
            if d < best:
                best = d

        for i in range(len(ts) - 1):
            a = ts[i]
            b = ts[i + 1]
            if b - a <= 1e-15:
                continue
            tm = 0.5 * (a + b)
            if c_xy + 2.0 * b_xy * tm + a_xy * tm * tm <= R * R:
                continue
            zm = z1 + tm * dz
            if z_min <= zm <= z_max:
                t_star = -b_xy / a_xy
                if a < t_star < b:
                    d = _dist_sq_at(t_star)
                    if d < best:
                        best = d
            else:
                z_cap = z_min if zm < z_min else z_max
                # Safeguarded Newton on convex f(t) = (r(t) - R)^2 + (z(t) - z_cap)^2
                r_a = math.sqrt(max(1e-30, c_xy + 2.0 * b_xy * a + a_xy * a * a))
                r_b = math.sqrt(max(1e-30, c_xy + 2.0 * b_xy * b + a_xy * b * b))
                fa = 2.0 * ((r_a - R) * (a_xy * a + b_xy) / r_a + dz * (z1 + a * dz - z_cap))
                fb = 2.0 * ((r_b - R) * (a_xy * b + b_xy) / r_b + dz * (z1 + b * dz - z_cap))
                if fa <= 0.0 <= fb:
                    lo, hi = a, b
                    t = tm
                    det = max(0.0, a_xy * c_xy - b_xy * b_xy)
                    for _ in range(16):
                        r = math.sqrt(max(1e-30, c_xy + 2.0 * b_xy * t + a_xy * t * t))
                        g = 2.0 * ((r - R) * (a_xy * t + b_xy) / r + dz * (z1 + t * dz - z_cap))
                        if abs(g) < 1e-13:
                            break
                        if g < 0.0:
                            lo = t
                        else:
                            hi = t
                        d2 = 2.0 * (dz * dz + a_xy - R * det / (r * r * r))
                        t_new = t - g / d2 if d2 > 1e-15 else 0.5 * (lo + hi)
                        if not (lo < t_new < hi):
                            t_new = 0.5 * (lo + hi)
                        if abs(t_new - t) < 1e-14:
                            t = t_new
                            break
                        t = t_new
                    d = _dist_sq_at(t)
                    if d < best:
                        best = d
        return best

    def check_capsule(self, p1: np.ndarray, p2: np.ndarray, capsule_radius: float) -> bool:
        """Check if a capsule intersects this cylinder (axis-aligned along Z)."""
        return self._check_capsule_coords(
            float(p1[0]), float(p1[1]), float(p1[2]),
            float(p2[0]), float(p2[1]), float(p2[2]),
            capsule_radius,
        )

    def _check_capsule_coords(
        self,
        x1: float,
        y1: float,
        z1: float,
        x2: float,
        y2: float,
        z2: float,
        capsule_radius: float,
    ) -> bool:
        """Fast scalar capsule check against this cylinder using unpacked float coordinates."""
        combined_radius = self.radius + capsule_radius
        if (z1 < self.z_min - capsule_radius and z2 < self.z_min - capsule_radius) or (
            z1 > self.z_max + capsule_radius and z2 > self.z_max + capsule_radius
        ):
            return False
        if (x1 < self._cx - combined_radius and x2 < self._cx - combined_radius) or (
            x1 > self._cx + combined_radius and x2 > self._cx + combined_radius
        ):
            return False
        if (y1 < self._cy - combined_radius and y2 < self._cy - combined_radius) or (
            y1 > self._cy + combined_radius and y2 > self._cy + combined_radius
        ):
            return False
        return (
            self._segment_cylinder_dist_sq_coords(x1, y1, z1, x2, y2, z2)
            <= capsule_radius * capsule_radius
        )

    def get_type(self) -> str:
        return "cylinder"


class CollisionManager(ABC):
    """
    Abstract collision manager.

    The robot model delegates collision queries here.
    """

    @abstractmethod
    def in_collision(self, q: np.ndarray) -> bool:
        """
        Check if a joint configuration is in collision.

        Args:
            q: Joint configuration, shape (dof,)

        Returns:
            True if in collision, False otherwise
        """
        pass


class NullCollisionManager(CollisionManager):
    """
    Collision-free world.

    Useful for:
    - Early planner development
    - Algorithm validation
    - Educational demos
    """

    def in_collision(self, q: np.ndarray) -> bool:
        """Check if a joint configuration is in collision."""
        return False


class _ShapeList(list):
    """List subclass that notifies its owning ShapeCollisionManager on mutation."""

    def __init__(self, owner: "ShapeCollisionManager", items=()):
        super().__init__(items)
        self._owner = owner

    def append(self, item):
        super().append(item)
        self._owner._cache_dirty = True

    def extend(self, items):
        super().extend(items)
        self._owner._cache_dirty = True

    def insert(self, index, item):
        super().insert(index, item)
        self._owner._cache_dirty = True

    def pop(self, index=-1):
        res = super().pop(index)
        self._owner._cache_dirty = True
        return res

    def remove(self, item):
        super().remove(item)
        self._owner._cache_dirty = True

    def clear(self):
        super().clear()
        self._owner._cache_dirty = True

    def __setitem__(self, index, value):
        super().__setitem__(index, value)
        self._owner._cache_dirty = True

    def __delitem__(self, index):
        super().__delitem__(index)
        self._owner._cache_dirty = True

    def __iadd__(self, items):
        res = super().__iadd__(items)
        self._owner._cache_dirty = True
        return res


class ShapeCollisionManager(CollisionManager):
    """
    Collision manager with geometric shapes.

    Checks robot links against collision shapes using forward kinematics.
    """

    def __init__(self, robot_model: RobotModel, shapes: Optional[List[CollisionShape]] = None):
        """
        Initialize shape collision manager.

        Args:
            robot_model: Robot model with FK capability
            shapes: List of collision shapes
        """
        self.robot = robot_model
        self._shapes = _ShapeList(self, shapes if shapes is not None else ())
        self._cache_dirty = True
        self._cached_entries = ()
        self._scene_aabb = None
        self.collision_log = []
        # UR5 link capsule radii (meters) matching consecutive link_positions() points:
        # base→shoulder, shoulder→upper_arm, upper_arm→upper_arm_end, upper_arm_end→forearm,
        # forearm→wrist_1, wrist_1→wrist_2, wrist_2→wrist_3, wrist_3→EE
        self._link_radii = [0.065, 0.060, 0.050, 0.045, 0.035, 0.040, 0.040, 0.035]

    @property
    def shapes(self) -> List[CollisionShape]:
        """List of collision shapes in the scene."""
        return self._shapes

    @shapes.setter
    def shapes(self, value: List[CollisionShape]):
        self._shapes = _ShapeList(self, value if value is not None else ())
        self._cache_dirty = True

    def _rebuild_cache(self):
        """Precompute per-shape fast dispatch entries and scene-wide AABB."""
        entries = []
        inf = float("inf")
        mn0 = mn1 = mn2 = inf
        mx0 = mx1 = mx2 = -inf
        all_bounded = True

        for shape in self._shapes:
            cls = type(shape)
            if cls is Box:
                entries.append((shape, 0, shape._check_capsule_coords))
                if shape._mn0 < mn0:
                    mn0 = shape._mn0
                if shape._mn1 < mn1:
                    mn1 = shape._mn1
                if shape._mn2 < mn2:
                    mn2 = shape._mn2
                if shape._mx0 > mx0:
                    mx0 = shape._mx0
                if shape._mx1 > mx1:
                    mx1 = shape._mx1
                if shape._mx2 > mx2:
                    mx2 = shape._mx2
            elif cls is Sphere:
                entries.append((shape, 0, shape._check_capsule_coords))
                r = shape.radius
                if shape._cx - r < mn0:
                    mn0 = shape._cx - r
                if shape._cy - r < mn1:
                    mn1 = shape._cy - r
                if shape._cz - r < mn2:
                    mn2 = shape._cz - r
                if shape._cx + r > mx0:
                    mx0 = shape._cx + r
                if shape._cy + r > mx1:
                    mx1 = shape._cy + r
                if shape._cz + r > mx2:
                    mx2 = shape._cz + r
            elif cls is Cylinder:
                entries.append((shape, 0, shape._check_capsule_coords))
                r = shape.radius
                if shape._cx - r < mn0:
                    mn0 = shape._cx - r
                if shape._cy - r < mn1:
                    mn1 = shape._cy - r
                if shape.z_min < mn2:
                    mn2 = shape.z_min
                if shape._cx + r > mx0:
                    mx0 = shape._cx + r
                if shape._cy + r > mx1:
                    mx1 = shape._cy + r
                if shape.z_max > mx2:
                    mx2 = shape.z_max
            elif hasattr(shape, "check_capsule"):
                entries.append((shape, 1, shape.check_capsule))
                all_bounded = False
            else:
                entries.append((shape, 2, shape.check_point))
                all_bounded = False

        self._cached_entries = tuple(entries)
        self._scene_aabb = (mn0, mn1, mn2, mx0, mx1, mx2) if (all_bounded and entries) else None
        self._cache_dirty = False

    def add_shape(self, shape: CollisionShape):
        """Add a collision shape to the scene."""
        self._shapes.append(shape)

    def clear_shapes(self):
        """Remove all collision shapes."""
        self._shapes.clear()
        self.collision_log.clear()

    def in_collision(self, q: np.ndarray) -> bool:
        """Check if a joint configuration is in collision using capsule-based link checking."""
        if not self._shapes:
            return False
        if self._cache_dirty:
            self._rebuild_cache()
        try:
            link_pos = self.robot.link_positions(q)
            n_segs = min(len(link_pos) - 1, len(self._link_radii))
            pts = (
                link_pos.tolist()
                if isinstance(link_pos, np.ndarray)
                else [[float(v) for v in p] for p in link_pos]
            )
            radii = self._link_radii
            entries = self._cached_entries
            scene_aabb = self._scene_aabb

            for i in range(n_segs):
                x1, y1, z1 = pts[i]
                x2, y2, z2 = pts[i + 1]
                radius = radii[i]
                if scene_aabb is not None:
                    s_mn0, s_mn1, s_mn2, s_mx0, s_mx1, s_mx2 = scene_aabb
                    if (
                        (x1 < s_mn0 - radius and x2 < s_mn0 - radius)
                        or (x1 > s_mx0 + radius and x2 > s_mx0 + radius)
                        or (y1 < s_mn1 - radius and y2 < s_mn1 - radius)
                        or (y1 > s_mx1 + radius and y2 > s_mx1 + radius)
                        or (z1 < s_mn2 - radius and z2 < s_mn2 - radius)
                        or (z1 > s_mx2 + radius and z2 > s_mx2 + radius)
                    ):
                        continue
                for shape, kind, fn in entries:
                    if kind == 0:
                        hit = fn(x1, y1, z1, x2, y2, z2, radius)
                    elif kind == 1:
                        hit = fn(link_pos[i], link_pos[i + 1], radius)
                    else:
                        hit = fn(link_pos[i]) or fn(link_pos[i + 1])
                    if hit:
                        p1_arr = np.array(pts[i], dtype=float)
                        p2_arr = np.array(pts[i + 1], dtype=float)
                        self.collision_log.append({
                            'config': q.copy(),
                            'segment': (p1_arr, p2_arr),
                            'radius': radius,
                            'shape_type': shape.get_type(),
                        })
                        return True
        except Exception:
            return True
        return False

    def get_collision_log(self) -> List[dict]:
        """Get log of all detected collisions. Each entry contains 'config', 'segment' (p1, p2),
        'radius', and 'shape_type' keys."""
        return self.collision_log.copy()

    def clear_log(self):
        """Clear the collision log."""
        self.collision_log.clear()


