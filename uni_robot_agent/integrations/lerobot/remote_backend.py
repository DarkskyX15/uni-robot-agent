"""Loopback HTTP client binding for an external simulated RobotHost."""

from __future__ import annotations

import hashlib
import json
import re
import threading
import uuid
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from uni_robot_agent.services.environment.contracts import (
    RequestIdentity,
    RequestRejected,
)

from .bridge import FeatureMapper, Measurement
from .config import RobotProfile, Station, validate_loopback_http

if TYPE_CHECKING:
    from lerobot_robot_remote import RemoteClient

_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,128}$")
_DEFAULT_MAX_POINTS = 500
_DEFAULT_LEASE_TTL_MS = 15000


@dataclass(frozen=True)
class RemoteObservation:
    measurement: Measurement
    revision: int
    boot_id: str


def _valid_id(value: object) -> bool:
    return isinstance(value, str) and bool(_ID_RE.fullmatch(value)) and value not in (".", "..")


def make_command_id(identity: RequestIdentity | None, seq: int) -> str:
    """Build a valid remote command ID bound to the RUA request identity when present."""
    if identity is not None:
        parts = (identity.episode_id, identity.sequence, identity.request_id)
        digest = hashlib.sha256(json.dumps(parts).encode("utf-8")).hexdigest()
        return f"rua-{digest}"
    return f"cmd-{seq}-{uuid.uuid4().hex[:12]}"


def expected_feature_specs(profile: RobotProfile) -> dict[str, dict[str, str]]:
    """Return expected native feature dtypes and units for a RobotProfile."""
    specs = {j.feature: {"dtype": "float", "unit": profile.unit} for j in profile.joints}
    gripper = profile.gripper
    gripper_unit = (
        "fraction"
        if gripper.closed == 0 and gripper.opened == 1 and not gripper.fingers
        else profile.unit
    )
    specs[gripper.feature] = {"dtype": "float", "unit": gripper_unit}
    return specs


def validate_manifest(
    manifest: object,
    station: Station,
    profile: RobotProfile,
    mapper: FeatureMapper,
    *,
    default_max_points: int = _DEFAULT_MAX_POINTS,
) -> tuple[str, int, int]:
    """Validate RobotHost identity, simulation mode, period, units and capabilities."""
    if not isinstance(manifest, dict):
        raise TypeError("Expected a RobotHost manifest mapping")
    if type(manifest.get("version")) is not int or manifest["version"] != 1:
        raise ValueError("Unsupported RobotHost protocol version")
    if manifest.get("robot_id") != station.robot_id:
        raise ValueError("Remote robot_id does not match station configuration")
    boot_id = manifest.get("boot_id")
    if not _valid_id(boot_id):
        raise ValueError("Invalid remote boot_id")
    if manifest.get("mode") != "simulate":
        raise ValueError("LeRobot remote backend admits simulation mode only")
    if manifest.get("profile") != station.profile:
        raise ValueError("Remote profile does not match station configuration")
    period_ms = manifest.get("period_ms")
    if type(period_ms) is not int or not 1 <= period_ms <= 1000 or 1000 % period_ms != 0:
        raise ValueError("Unsupported remote trajectory period_ms")
    capabilities = manifest.get("capabilities")
    if not isinstance(capabilities, list) or not all(isinstance(c, str) for c in capabilities):
        raise ValueError("Invalid remote capabilities list")
    if "observe" not in capabilities:
        raise ValueError("Remote host does not advertise observe capability")
    if station.mode == "simulate" and not ({"trajectory", "stop"} <= set(capabilities)):
        raise ValueError("Remote host is read-only; trajectory and stop capabilities are required")
    features = manifest.get("features")
    expected = expected_feature_specs(profile)
    if not isinstance(features, dict) or features.keys() != mapper.features.keys() or features != expected:
        raise ValueError("Remote feature schema or units do not match profile")
    max_points = manifest.get("max_points", default_max_points)
    if type(max_points) is not int or max_points < 1:
        raise ValueError("Invalid remote max_points limit")
    return boot_id, period_ms, max_points


class RemoteBackend:
    """Own one loopback RemoteClient connection, optional lease renewal, and command journal."""

    def __init__(
        self,
        station: Station,
        profile: RobotProfile,
        mapper: FeatureMapper,
        *,
        client: RemoteClient | None = None,
        auto_renew: bool = True,
    ):
        if station.backend != "remote" or station.device_url is None:
            raise ValueError("RemoteBackend requires backend='remote' and a loopback device_url")
        endpoint = validate_loopback_http(station.device_url)
        from lerobot_robot_remote import RemoteClient
        from lerobot_robot_remote.protocol import MAX_POINTS, limits

        if client is None:
            client = RemoteClient(endpoint=endpoint, robot_id=station.robot_id, profile=station.profile)

        self.station = station
        self.profile = profile
        self.mapper = mapper
        self.client = client
        self._limits = limits(station.profile)
        self.auto_renew = auto_renew
        self.lease_ttl_ms = station.lease_ttl_ms or _DEFAULT_LEASE_TTL_MS
        self._lock = threading.Lock()
        self._lease_op_lock = threading.Lock()
        self._renew_stop = threading.Event()
        self._renew_thread: threading.Thread | None = None
        self._has_lease = False
        self._lease_error: Exception | None = None
        self._active_command_id: str | None = None
        self._command_seq = 0
        self._closed = False
        self.unresolved_command_id: str | None = None
        self.command_journal: list[dict[str, Any]] = []
        self.record_submission: Callable[[dict[str, Any]], None] | None = None
        self.boot_id = ""
        self.period_ms = 20
        self.hz = 50
        self.max_points = MAX_POINTS
        self.manifest: dict[str, Any] = {}

        try:
            self.client.connect()
            self.manifest = self.client.manifest
            self.boot_id, self.period_ms, self.max_points = validate_manifest(
                self.manifest,
                station,
                profile,
                mapper,
                default_max_points=MAX_POINTS,
            )
            self.hz = 1000 // self.period_ms
            if station.mode == "simulate":
                self.client.acquire_control(ttl_ms=self.lease_ttl_ms)
                with self._lock:
                    self._has_lease = True
                if self.auto_renew:
                    self._start_renewer()
        except BaseException:
            self.close()
            raise

    def _start_renewer(self) -> None:
        interval = max(0.05, min(self.lease_ttl_ms / 3000.0, 5.0))
        self._renew_stop.clear()
        thread = threading.Thread(
            target=self._renew_loop,
            args=(interval,),
            name=f"lerobot-lease-renew-{self.station.robot_id}",
            daemon=True,
        )
        self._renew_thread = thread
        thread.start()

    def _renew_loop(self, interval: float) -> None:
        while not self._renew_stop.wait(interval):
            with self._lock:
                if self._closed or not self._has_lease:
                    return
            try:
                with self._lease_op_lock:
                    with self._lock:
                        if self._closed or not self._has_lease:
                            return
                    self.client.renew_control()
            except Exception as exc:  # noqa: BLE001 - any renewal failure revokes local control
                with self._lock:
                    if not self._closed:
                        self._has_lease = False
                        self._lease_error = exc
                return

    @property
    def has_lease(self) -> bool:
        with self._lock:
            return self._has_lease

    @property
    def active_command_id(self) -> str | None:
        with self._lock:
            return self._active_command_id

    def mark_lease_lost(self, error: Exception | None = None) -> None:
        with self._lock:
            self._has_lease = False
            if error is not None and self._lease_error is None:
                self._lease_error = error
        self._renew_stop.set()

    def observe(self) -> RemoteObservation:
        sample = self.client.observe()
        if not isinstance(sample, dict):
            raise TypeError("Invalid remote observation payload")
        if sample.get("robot_id") != self.station.robot_id or sample.get("boot_id") != self.boot_id:
            raise ValueError("Remote robot or host boot identity changed")
        revision = sample.get("revision")
        if type(revision) is not int or revision < 0:
            raise ValueError("Invalid remote observation revision")
        measurement = self.mapper.decode(sample.get("state"))
        return RemoteObservation(measurement=measurement, revision=revision, boot_id=self.boot_id)

    def encode_trajectory(self, samples: list[Measurement]) -> list[dict[str, float]]:
        if not samples:
            raise RequestRejected("Planned trajectory is empty")
        if len(samples) > self.max_points:
            raise RequestRejected(
                f"Planned trajectory ({len(samples)} points) exceeds remote limit ({self.max_points})"
            )
        points: list[dict[str, float]] = []
        for sample in samples:
            try:
                encoded = self.mapper.encode(sample)
            except ValueError as error:
                raise RequestRejected(str(error)) from error
            for key, (low, high) in self._limits.items():
                if key in encoded and not low <= encoded[key] <= high:
                    raise RequestRejected(f"Planned trajectory exceeds remote limit for {key}")
            points.append(encoded)
        return points

    def renew_lease(self) -> dict[str, Any]:
        with self._lock:
            has_lease = self._has_lease
            lease_error = self._lease_error
        if not has_lease:
            raise PermissionError("Control lease is no longer held") from lease_error
        try:
            with self._lease_op_lock:
                return self.client.renew_control()
        except Exception as exc:
            self.mark_lease_lost(exc)
            raise

    def prepare_command(
        self,
        point_count: int,
        expected_revision: int,
        *,
        identity: RequestIdentity | None = None,
    ) -> str:
        self._command_seq += 1
        command_id = make_command_id(identity, self._command_seq)
        entry = {
            "command_id": command_id,
            "boot_id": self.boot_id,
            "robot_id": self.station.robot_id,
            "expected_revision": expected_revision,
            "points": point_count,
            "episode_id": identity.episode_id if identity is not None else None,
            "request_id": identity.request_id if identity is not None else None,
            "sequence": identity.sequence if identity is not None else None,
        }
        if self.record_submission is not None:
            try:
                self.record_submission(entry)
            except OSError as error:
                raise RequestRejected("Failed to record device command before submission") from error
        self.command_journal.append(entry)
        return command_id

    def submit_and_wait(
        self,
        command_id: str,
        points: list[dict[str, float]],
        expected_revision: int,
    ) -> tuple[dict[str, Any], bool]:
        """Submit one encoded trajectory without replay and wait for a terminal receipt."""
        with self._lock:
            self._active_command_id = command_id
        timed_out = False
        try:
            receipt = self.client.submit_trajectory(command_id, points, expected_revision)
            if receipt.get("status") == "running":
                timeout_s = len(points) * self.period_ms / 1000.0 + 5.0
                try:
                    receipt = self.client.wait_for_receipt(command_id, timeout_s=timeout_s)
                except TimeoutError:
                    timed_out = True
                    receipt = self.client.stop(command_id)
            return receipt, timed_out
        finally:
            with self._lock:
                if self._active_command_id == command_id:
                    self._active_command_id = None

    def stop(self, command_id: str | None = None) -> dict[str, Any] | None:
        """Send an explicit stop for an active or named command without holding the motion lock."""
        with self._lock:
            target = command_id if command_id is not None else self._active_command_id
            has_lease = self._has_lease
        if target is None or not has_lease:
            return None
        return self.client.stop(target)

    def close(self) -> bool:
        """Stop lease renewal, stop any active command, release lease, and close transport.

        Returns True when stop or lease release could not be confirmed.
        """
        with self._lock:
            if self._closed:
                return False
            self._closed = True
            active = self._active_command_id
            has_lease = self._has_lease
            renew_thread = self._renew_thread
            self._renew_thread = None

        self._renew_stop.set()
        if renew_thread is not None and renew_thread is not threading.current_thread():
            renew_thread.join(timeout=5.0)

        stop_unconfirmed = False
        if active is not None and has_lease:
            try:
                receipt = self.client.stop(active)
                if not isinstance(receipt, dict) or receipt.get("stop_confirmed") is not True:
                    stop_unconfirmed = True
                    self.unresolved_command_id = active
            except Exception:  # noqa: BLE001 - cleanup must still release the lease
                stop_unconfirmed = True
                self.unresolved_command_id = active
        try:
            self.client.disconnect()
        except Exception:  # noqa: BLE001 - preserve uncertainty during shutdown
            if has_lease:
                stop_unconfirmed = True
        finally:
            with self._lock:
                self._has_lease = False
                self._active_command_id = None
        return stop_unconfirmed
