"""LeRobot position features. Device lifecycle stays outside the mapping layer."""

from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Real
from typing import Protocol

from .config import RobotProfile


class PositionRobot(Protocol):
    """Position-only subset of LeRobot Robot, supplied by the environment owner."""

    @property
    def observation_features(self) -> dict: ...
    @property
    def action_features(self) -> dict: ...
    def get_observation(self) -> dict: ...
    def send_action(self, action: dict[str, float]) -> dict: ...


@dataclass(frozen=True)
class Measurement:
    joints: tuple[float, ...]
    opening: float


class FeatureMapper:
    def __init__(self, profile: RobotProfile):
        self.profile = profile
        self.scale = math.pi / 180 if profile.unit == "degree" else 1.0
        self.features = {j.feature: float for j in profile.joints}
        self.features[profile.gripper.feature] = float

    def validate(self, robot: PositionRobot) -> None:
        if robot.action_features != self.features or any(
            robot.observation_features.get(name) is not float for name in self.features
        ):
            raise ValueError("LeRobot position features differ from the profile")

    def encode(self, measurement: Measurement) -> dict[str, float]:
        g = self.profile.gripper
        if not 0 <= measurement.opening <= 1 or not all(map(math.isfinite, measurement.joints)):
            raise ValueError("Invalid joint target or opening")
        result = {
            j.feature: (q - j.offset_rad) * j.direction / self.scale
            for j, q in zip(self.profile.joints, measurement.joints, strict=True)
        }
        result[g.feature] = g.closed + measurement.opening * (g.opened - g.closed)
        return result

    def decode(self, row: dict) -> Measurement:
        for name in self.features:
            value = row.get(name)
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError(f"Missing or invalid LeRobot position: {name}")
        g = self.profile.gripper
        opening = (row[g.feature] - g.closed) / (g.opened - g.closed)
        if not 0 <= opening <= 1:
            raise ValueError("Opening outside calibration")
        joints = tuple(row[j.feature] * self.scale * j.direction + j.offset_rad for j in self.profile.joints)
        return Measurement(joints, opening)


class FakeRobot:
    """Deterministic in-memory follower. Failure injection is local to CPU tests."""

    def __init__(self, mapper: FeatureMapper):
        self.action_features = dict(mapper.features)
        self.observation_features = dict(mapper.features)
        self._state = mapper.encode(Measurement(mapper.profile.home_rad, 1.0))
        self.fault: str | None = None
        self.writes = 0

    def get_observation(self) -> dict[str, float]:
        if self.fault == "stale_feedback":
            raise RuntimeError("Stale simulated measurement")
        row = self._state.copy()
        if self.fault == "missing_joint":
            row.pop(next(iter(row)))
        return row

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        if action.keys() != self.action_features.keys():
            raise ValueError("Expected one complete set of position targets")
        self.writes += 1
        if self.fault != "tracking_error":
            self._state = action.copy()
        if self.fault in ("lost_ack", "stop_unconfirmed"):
            raise TimeoutError("Missing simulated acknowledgement")
        return action.copy()


class LeRobotBridge:
    def __init__(self, robot: PositionRobot, mapper: FeatureMapper):
        mapper.validate(robot)
        self.robot = robot
        self.mapper = mapper

    def read(self) -> Measurement:
        return self.mapper.decode(self.robot.get_observation())

    def send_target(self, target: Measurement) -> Measurement:
        """Return the applied target. The caller must measure actual state independently."""
        return self.mapper.decode(self.robot.send_action(self.mapper.encode(target)))
