"""Whole-path preflight for a stepped position simulator, with no wall-clock servo."""

from __future__ import annotations

import math

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

from uni_robot_agent.services.environment.contracts import (
    JointTarget,
    PathCommand,
    RequestRejected,
)

from .bridge import Measurement
from .collision import CollisionScene
from .kinematics import Kinematics, as_matrix

HZ = 50


class Planner:
    def __init__(self, kin: Kinematics, scene: CollisionScene, *, hz: int = HZ):
        if hz <= 0:
            raise ValueError("Control frequency must be positive")
        self.kin = kin
        self.scene = scene
        self.hz = hz

    def _waypoints(self, q: np.ndarray, target, command: PathCommand) -> list[np.ndarray]:
        if isinstance(target, JointTarget):
            if len(target.joints) != len(q) or not np.allclose(target.joints, q, rtol=0, atol=1e-9):
                raise RequestRejected("Joint targets may only hold measured angles")
            return [q, q]

        start = self.kin.forward(q)
        goal = as_matrix(target.pose)
        delta = goal[:3, 3] - start[:3, 3]
        rotation = Rotation.from_matrix(goal[:3, :3] @ start[:3, :3].T).as_rotvec()
        travel = np.linalg.norm(delta) + self.kin.radius * np.linalg.norm(rotation)
        if travel > command.segment_m * command.max_segments or travel > 2:
            raise RequestRejected("Requested path exceeds travel budget")
        # Refine each segment internally for warm-started IK.
        count = max(1, math.ceil(travel / min(command.segment_m, 0.01)))
        result = [q]
        for fraction in np.linspace(0, 1, count + 1)[1:]:
            site = start.copy()
            site[:3, 3] += fraction * delta
            site[:3, :3] = Rotation.from_rotvec(fraction * rotation).as_matrix() @ start[:3, :3]
            solution = self.kin.inverse(site, result[-1])
            if np.max(np.abs(solution - result[-1])) > 0.35:
                raise RequestRejected("Discontinuous IK branch")
            result.append(solution)
        return result

    def plan(self, current: Measurement, command: PathCommand, remaining: int) -> list[Measurement]:
        (target,) = command.arms.values()
        if command.min_duration_s > remaining / self.hz:
            raise RequestRejected("Requested duration exceeds episode budget")
        points = self._waypoints(np.asarray(current.joints), target, command)
        openings = np.linspace(current.opening, target.gripper, len(points))
        path = np.column_stack((points, openings))
        # Repeated endpoints impose zero initial/final speed. Parameterize in
        # knot units, then scale by peak velocity and acceleration per axis.
        knots = np.arange(-1, len(points) + 1)
        curve = PchipInterpolator(knots, np.vstack([path[0], path, path[-1]]), axis=0)
        # Upper bounds over each unit interval of a cubic polynomial.
        a, b, c = curve.c[:3, 1:-1]
        velocity = np.r_[np.minimum(self.kin.velocity, 1.0), 4.0]
        acceleration = np.r_[np.full(len(current.joints), 5.0), 40.0]
        seconds = max(
            np.max(np.abs([c, b + c, 3 * a + 2 * b + c]) / velocity),
            np.sqrt(np.max(np.abs([2 * b, 6 * a + 2 * b]) / acceleration)),
        )
        segments = len(points) - 1
        duration = max(command.min_duration_s, seconds * segments)
        ticks = max(segments, math.ceil(duration * self.hz - 1e-10))
        if ticks > remaining:
            raise RequestRejected("Planned trajectory exceeds episode budget")
        result = []
        for sample in curve(np.linspace(0, segments, ticks + 1)[1:]):
            q, opening = sample[:-1], float(np.clip(sample[-1], 0, 1))
            self.scene.check(self.kin.frames(q, opening))
            result.append(Measurement(tuple(q.tolist()), opening))
        return result
