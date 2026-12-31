"""Validated, hardware-free station settings and LeRobot feature profiles."""

import re
from pathlib import Path
from typing import Literal, Self
from urllib.parse import urlsplit

from pydantic import BaseModel, ConfigDict, Field, model_validator

ROOT = Path(__file__).parent
_REMOTE_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,128}$")


def validate_loopback_http(endpoint: str) -> str:
    """Require an IPv4 loopback HTTP origin with an explicit port and no path."""
    url = urlsplit(endpoint)
    try:
        port = url.port
    except ValueError as exc:
        raise ValueError("Remote device_url must be http://127.0.0.1:PORT") from exc
    if (
        url.scheme != "http"
        or url.hostname != "127.0.0.1"
        or url.username is not None
        or url.password is not None
        or not port
        or url.path not in ("", "/")
        or url.query
        or url.fragment
    ):
        raise ValueError("Remote device_url must be http://127.0.0.1:PORT")
    return f"http://127.0.0.1:{port}"


class Settings(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)


class Box(Settings):
    center_m: tuple[float, float, float]
    size_m: tuple[float, float, float]

    @model_validator(mode="after")
    def check_size(self) -> Self:
        if min(self.size_m) <= 0:
            raise ValueError("Obstacle sizes must be positive")
        return self


class Station(Settings):
    robot_id: str = Field(min_length=1, pattern=r"^\S+$")
    profile: Literal["openarm", "fake6"]
    mode: Literal["readonly", "simulate"] = "readonly"
    backend: Literal["local", "remote"] = "local"
    device_url: str | None = None
    lease_ttl_ms: int | None = Field(default=None, ge=100, le=30000)
    max_steps: int = Field(default=3000, ge=1, le=100000)
    obstacles: tuple[Box, ...] = ()
    # World placement of the URDF root, using fixed-axis XYZ radians.
    base_pose: tuple[float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0)

    @model_validator(mode="after")
    def check_backend(self) -> Self:
        if self.backend == "local":
            if self.device_url is not None or self.lease_ttl_ms is not None:
                raise ValueError("Remote device options require backend: remote")
            return self
        if self.device_url is None:
            raise ValueError("Remote backend requires device_url")
        validate_loopback_http(self.device_url)
        if not _REMOTE_ID_RE.fullmatch(self.robot_id) or self.robot_id in (".", ".."):
            raise ValueError("Remote robot_id must use 1-128 [A-Za-z0-9_.-] characters")
        return self

    @classmethod
    def load(cls, path: Path) -> Self:
        import yaml

        return cls.model_validate(yaml.safe_load(path.read_text(encoding="utf-8")))


class JointMapping(Settings):
    joint: str = Field(min_length=1)
    feature: str = Field(min_length=1)
    direction: Literal[-1, 1] = 1
    offset_rad: float = 0


class GripperMapping(Settings):
    feature: str = Field(min_length=1)
    closed: float
    opened: float
    # Finger joints in the URDF follow the same calibrated motor angle.
    fingers: tuple[str, ...] = ()


class RobotProfile(Settings):
    arm: str = Field(min_length=1)
    camera: str = Field(min_length=1)
    grasp_frame: str = Field(min_length=1)
    unit: Literal["degree", "radian"]
    joints: tuple[JointMapping, ...] = Field(min_length=1)
    gripper: GripperMapping
    home_rad: tuple[float, ...]
    model_sha256: str = Field(pattern="^[a-f0-9]{64}$")

    @model_validator(mode="after")
    def validate_layout(self) -> Self:
        names = [j.joint for j in self.joints] + list(self.gripper.fingers)
        fields = [j.feature for j in self.joints] + [self.gripper.feature, self.camera]
        if len(set(names)) != len(names) or len(set(fields)) != len(fields):
            raise ValueError("Duplicate joint or LeRobot feature")
        if len(self.joints) != len(self.home_rad) or self.gripper.closed == self.gripper.opened:
            raise ValueError("Invalid home configuration or gripper calibration")
        return self

    @classmethod
    def load(cls, station: Station) -> Self:
        import yaml

        path = ROOT / "profiles" / f"{station.profile}.yaml"
        return cls.model_validate(yaml.safe_load(path.read_text(encoding="utf-8")))
