"""One LeRobot episode with a local or loopback simulation backend."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import numpy as np
from PIL import Image, ImageDraw

from uni_robot_agent.services.environment.contracts import (
    ArmDescription,
    ArmState,
    CameraDescription,
    EnvironmentDescription,
    EnvironmentState,
    PathCommand,
    RequestIdentity,
    RequestRejected,
    StepReceipt,
)
from uni_robot_agent.services.environment.snapshots import (
    CameraFrame,
    CapturedObservation,
)

from .bridge import FakeRobot, FeatureMapper, LeRobotBridge, Measurement
from .collision import CollisionScene
from .config import RobotProfile, Station
from .kinematics import Kinematics, as_pose
from .motion import HZ, Planner

if TYPE_CHECKING:
    from lerobot_robot_remote import RemoteClient

    from .remote_backend import RemoteBackend


def _matches(a: Measurement, b: Measurement, *, atol: float = 1e-8) -> bool:
    return bool(np.allclose(a.joints, b.joints, rtol=0, atol=atol) and abs(a.opening - b.opening) < atol)


class Adapter:
    def __init__(
        self,
        station: Station,
        episode_id: str,
        *,
        remote_client: RemoteClient | None = None,
        auto_renew_lease: bool = True,
    ):
        self.station = station
        self.episode_id = episode_id
        self.profile = profile = RobotProfile.load(station)
        self.kin = Kinematics(station, profile)
        mapper = FeatureMapper(profile)
        self.mapper = mapper
        self.robot: FakeRobot | None = None
        self.bridge: LeRobotBridge | None = None
        self.remote: RemoteBackend | None = None
        self.hz = HZ
        self.steps = 0
        self.version = 0
        self.opening_command = 0.0
        self.blocked = False
        self.closed = False
        self.outcome = None

        if station.backend == "remote":
            from .remote_backend import RemoteBackend

            self.remote = RemoteBackend(
                station,
                profile,
                mapper,
                client=remote_client,
                auto_renew=auto_renew_lease,
            )
            self.hz = self.remote.hz
        else:
            if remote_client is not None:
                raise ValueError("remote_client requires backend='remote'")
            self.robot = FakeRobot(mapper)
            self.bridge = LeRobotBridge(self.robot, mapper)

        try:
            self.planner = Planner(self.kin, CollisionScene(self.kin, station.obstacles), hz=self.hz)
            home = self._read_measurement()[0]
            self.planner.scene.check(self.kin.frames(np.array(home.joints), home.opening))
            self.opening_command = home.opening
        except BaseException:
            self.close()
            raise

        metadata: dict[str, Any] = {
            "robot_id": station.robot_id,
            "profile": station.profile,
            "backend": station.backend,
            "simulation": True,
            "physical_hardware": False,
            "execute": station.mode == "simulate",
            "motion_execution": "wholepath",
            "normalized_opening_tolerance": 0.001,
            "finish_statuses": ["success", "failure", "give_up"],
            "model_sha256": profile.model_sha256,
            "base_pose": list(station.base_pose),
            "obstacles": [box.model_dump() for box in station.obstacles],
        }
        if self.remote is not None:
            metadata["remote_boot_id"] = self.remote.boot_id
            metadata["remote_period_ms"] = self.remote.period_ms

        self.description = EnvironmentDescription(
            arms=[
                ArmDescription(
                    name=profile.arm,
                    control_frame=profile.grasp_frame,
                    grasp_site_description="Fixed URDF TCP at the simulated grasp site. "
                    "Opening is normalized, 0 closed and 1 open.",
                    rotation_radius_m=self.kin.radius,
                    joint_names=self.kin.names,
                )
            ],
            cameras=[CameraDescription(name=profile.camera, has_depth=False, has_calibration=False)],
            control_frequency_hz=self.hz,
            max_episode_steps=station.max_steps,
            observation_interval_steps=station.max_steps + 1,
            metadata=metadata,
        )

    def _read_measurement(self) -> tuple[Measurement, int | None]:
        if self.remote is not None:
            obs = self.remote.observe()
            return obs.measurement, obs.revision
        assert self.bridge is not None
        return self.bridge.read(), None

    def read_state(self) -> EnvironmentState:
        measured, revision = self._read_measurement()
        pose = as_pose(self.kin.forward(np.array(measured.joints)))
        arm = ArmState(
            control_pose=pose,
            joints=list(measured.joints),
            gripper=measured.opening,
            gripper_command=self.opening_command,
            metadata={"gripper_opening_measured": True},
        )
        metadata: dict[str, Any] = {"motion_blocked": self.blocked}
        if self.remote is not None:
            metadata["remote_boot_id"] = self.remote.boot_id
            metadata["remote_revision"] = revision
        return EnvironmentState(
            arms={self.profile.arm: arm},
            state_version=self.version,
            native_steps=self.steps,
            ended=self.closed or self.steps >= self.station.max_steps,
            metadata=metadata,
        )

    def _require_path(self, command: PathCommand) -> None:
        if self.station.mode != "simulate":
            raise RequestRejected("This simulation is read-only")
        if self.closed or self.blocked or self.steps >= self.station.max_steps:
            raise RequestRejected("Episode cannot accept more motion")
        if set(command.arms) != {self.profile.arm}:
            raise RequestRejected("Expected exactly the configured arm")

    def step_path(self, command: PathCommand) -> StepReceipt:
        return self._step_path(command, identity=None)

    def step_path_for_request(self, command: PathCommand, identity: RequestIdentity) -> StepReceipt:
        return self._step_path(command, identity=identity)

    def _step_path(self, command: PathCommand, *, identity: RequestIdentity | None) -> StepReceipt:
        self._require_path(command)
        if self.remote is not None:
            return self._step_path_remote(command, identity=identity)
        return self._step_path_local(command, identity=identity)

    def _step_path_local(self, command: PathCommand, *, identity: RequestIdentity | None) -> StepReceipt:
        assert self.bridge is not None
        req_meta = {"request_id": identity.request_id} if identity is not None else {}
        try:
            samples = self.planner.plan(self.bridge.read(), command, self.station.max_steps - self.steps)
        except RequestRejected as error:
            return StepReceipt(
                accepted=False,
                state=self.read_state(),
                execution_outcome="none",
                stop_confirmed=True,
                diagnostics={"reason": "planning_rejected", "message": str(error), **req_meta},
            )
        self.version += 1
        for target in samples:
            self.steps += 1
            try:
                applied = self.bridge.send_target(target)
                self.opening_command = applied.opening
                measured = self.bridge.read()
            except (TimeoutError, RuntimeError, ValueError) as error:
                self.blocked = True
                return StepReceipt(
                    accepted=False,
                    state=self.read_state(),
                    execution_outcome="unknown",
                    stop_confirmed=False,
                    requires_operator_recovery=True,
                    diagnostics={"reason": "operator_recovery_required", "message": str(error), **req_meta},
                )
            if not _matches(target, applied) or not _matches(applied, measured):
                return StepReceipt(
                    accepted=False,
                    state=self.read_state(),
                    execution_outcome="partial",
                    stop_confirmed=True,
                    diagnostics={"reason": "tracking_interrupted", **req_meta},
                )
        return StepReceipt(
            accepted=True,
            state=self.read_state(),
            stop_confirmed=True,
            diagnostics={"reason": "completed", "ticks": len(samples), **req_meta},
        )

    def _remote_diagnostics(
        self,
        command_id: str | None,
        *,
        identity: RequestIdentity | None,
        **extra: Any,
    ) -> dict[str, Any]:
        diag: dict[str, Any] = {"boot_id": self.remote.boot_id, **extra}
        if command_id is not None:
            diag["command_id"] = command_id
        if identity is not None:
            diag["request_id"] = identity.request_id
        return diag

    def _remote_recovery_receipt(
        self,
        error: Exception,
        *,
        command_id: str | None,
        identity: RequestIdentity | None,
        execution_outcome: str,
        stop_confirmed: bool,
    ) -> StepReceipt:
        try:
            state = self.read_state()
        except Exception as read_error:
            raise RuntimeError(f"Unresolved remote state after error: {error}") from read_error
        return StepReceipt(
            accepted=False,
            state=state,
            execution_outcome=execution_outcome,
            stop_confirmed=stop_confirmed,
            requires_operator_recovery=True,
            diagnostics=self._remote_diagnostics(
                command_id,
                identity=identity,
                reason="operator_recovery_required",
                message=str(error),
            ),
        )

    def _step_path_remote(self, command: PathCommand, *, identity: RequestIdentity | None) -> StepReceipt:
        assert self.remote is not None
        obs = self.remote.observe()
        try:
            samples = self.planner.plan(obs.measurement, command, self.station.max_steps - self.steps)
            points = self.remote.encode_trajectory(samples)
        except RequestRejected as error:
            return StepReceipt(
                accepted=False,
                state=self.read_state(),
                execution_outcome="none",
                stop_confirmed=True,
                diagnostics=self._remote_diagnostics(
                    None,
                    identity=identity,
                    reason="planning_rejected",
                    message=str(error),
                ),
            )

        try:
            self.remote.renew_lease()
        except Exception as error:  # noqa: BLE001 - fail closed on any remote control error
            self.blocked = True
            return self._remote_recovery_receipt(
                error,
                command_id=None,
                identity=identity,
                execution_outcome="none",
                stop_confirmed=True,
            )

        command_id = self.remote.prepare_command(len(points), obs.revision, identity=identity)
        try:
            receipt, timed_out = self.remote.submit_and_wait(command_id, points, obs.revision)
        except PermissionError as error:
            self.remote.mark_lease_lost(error)
            self.blocked = True
            return self._remote_recovery_receipt(
                error,
                command_id=command_id,
                identity=identity,
                execution_outcome="none",
                stop_confirmed=False,
            )
        except Exception as error:  # noqa: BLE001 - fail closed on any remote control error
            self.blocked = True
            self.remote.unresolved_command_id = command_id
            return self._remote_recovery_receipt(
                error,
                command_id=command_id,
                identity=identity,
                execution_outcome="unknown",
                stop_confirmed=False,
            )

        return self._reconcile_remote_receipt(
            command_id,
            samples,
            receipt,
            timed_out=timed_out,
            identity=identity,
        )

    def _reconcile_remote_receipt(
        self,
        command_id: str,
        samples: list[Measurement],
        receipt: dict[str, Any],
        *,
        timed_out: bool,
        identity: RequestIdentity | None,
    ) -> StepReceipt:
        status = receipt.get("status")
        executed = receipt.get("executed")
        reason = receipt.get("reason", "")
        stop_confirmed = receipt.get("stop_confirmed")
        if (
            receipt.get("command_id") != command_id
            or status not in ("running", "completed", "interrupted", "rejected", "unknown")
            or type(executed) is not int
            or not 0 <= executed <= len(samples)
            or not isinstance(reason, str)
            or type(stop_confirmed) is not bool
        ):
            self.blocked = True
            self.remote.unresolved_command_id = command_id
            return self._remote_recovery_receipt(
                ValueError("Malformed remote trajectory receipt"),
                command_id=command_id,
                identity=identity,
                execution_outcome="unknown",
                stop_confirmed=False,
            )

        diag = self._remote_diagnostics(
            command_id,
            identity=identity,
            remote_status=status,
            remote_reason=reason,
            executed=executed,
            ticks=executed,
            stop_confirmed=stop_confirmed,
        )
        if timed_out:
            diag["timed_out"] = True

        if status == "rejected" and executed == 0 and not timed_out:
            return StepReceipt(
                accepted=False,
                state=self.read_state(),
                execution_outcome="none",
                stop_confirmed=stop_confirmed,
                diagnostics={
                    **diag,
                    "reason": "planning_rejected",
                    "message": reason or "Remote host rejected trajectory",
                },
            )

        self.version += 1
        self.steps += executed
        if executed > 0:
            self.opening_command = samples[min(executed, len(samples)) - 1].opening

        if status == "completed" and not timed_out and stop_confirmed and executed == len(samples):
            state = self.read_state()
            arm = state.arms[self.profile.arm]
            measured = Measurement(tuple(arm.joints), arm.gripper)
            if not _matches(samples[-1], measured, atol=1e-6):
                return StepReceipt(
                    accepted=False,
                    state=state,
                    execution_outcome="partial",
                    stop_confirmed=True,
                    diagnostics={
                        **diag,
                        "reason": "tracking_interrupted",
                        "message": "Measured end state differs from planned target",
                    },
                )
            return StepReceipt(
                accepted=True,
                state=state,
                stop_confirmed=True,
                diagnostics={**diag, "reason": "completed"},
            )

        if status == "interrupted" and stop_confirmed:
            return StepReceipt(
                accepted=False,
                state=self.read_state(),
                execution_outcome="partial" if executed > 0 else "none",
                stop_confirmed=True,
                diagnostics={
                    **diag,
                    "reason": "tracking_interrupted",
                    "message": reason or "Remote trajectory interrupted",
                },
            )

        self.blocked = True
        self.remote.unresolved_command_id = command_id
        return StepReceipt(
            accepted=False,
            state=self.read_state(),
            execution_outcome="unknown",
            stop_confirmed=False,
            requires_operator_recovery=True,
            diagnostics={
                **diag,
                "reason": "operator_recovery_required",
                "message": reason or "Remote trajectory ended without confirmed stop",
            },
        )

    def stop(self, command_id: str | None = None) -> dict[str, Any] | None:
        """Request an out-of-band stop on the remote host for an active or named command."""
        if self.remote is None:
            return None
        try:
            receipt = self.remote.stop(command_id)
        except Exception:
            self.blocked = True
            if command_id is not None:
                self.remote.unresolved_command_id = command_id
            raise
        if receipt is not None and receipt.get("stop_confirmed") is not True:
            self.blocked = True
            self.remote.unresolved_command_id = receipt.get("command_id", command_id)
        return receipt

    def step_pose(self, command):
        raise RequestRejected("Only whole-path commands are supported")

    def step_joints(self, command):
        raise RequestRejected("Joint motion is unavailable")

    def step_native(self, command):
        raise RequestRejected("Native actions are unavailable")

    def validate_commands(self, commands, mode):
        raise RequestRejected("Actor commands are unavailable")

    def preview_joints(self, commands):
        raise RequestRejected("Joint previews are unavailable")

    def capture(self, cameras=None, *, high_resolution=False) -> CapturedObservation:
        if cameras is not None and cameras != [self.profile.camera]:
            raise RequestRejected("Unknown camera selection")
        state = self.read_state()
        arm = state.arms[self.profile.arm]
        frames = self.kin.frames(np.asarray(arm.joints), arm.gripper)
        rgb = _diagram(self.kin, frames, arm.gripper)
        return CapturedObservation(
            self.episode_id,
            self.version,
            self.steps / self.hz,
            state.model_dump(mode="json"),
            {self.profile.camera: CameraFrame(rgb)},
            truncated=state.ended,
        )

    def finish(self, reason: str, status: str | None = None) -> dict:
        if self.outcome is None:
            self.closed = True
            if self.remote is not None and self.remote.close():
                self.blocked = True
            self.outcome = {
                "task_success": None,
                "reason": reason,
                "reported_status": status,
                "native_steps": self.steps,
                "execution_uncertain": self.blocked,
            }
            if self.remote is not None:
                self.outcome["remote_boot_id"] = self.remote.boot_id
                if self.remote.unresolved_command_id is not None:
                    self.outcome["pending_command_id"] = self.remote.unresolved_command_id
        return self.outcome

    def close(self) -> None:
        self.closed = True
        if self.remote is not None and self.remote.close():
            self.blocked = True


def _diagram(kin: Kinematics, frames: dict[str, np.ndarray], opening: float) -> np.ndarray:
    """Uncalibrated orthographic diagnostics, never a sensor or a source of depth."""
    image = Image.new("RGB", (800, 420), "#142031")
    draw = ImageDraw.Draw(image)
    chain = [kin.root] + [j.child for j in kin.chain if j.index is not None] + [kin.tcp]
    points = np.array([frames[name][:3, 3] - kin.base[:3, 3] for name in chain])
    for x, axis, label in [(200, 1, "TOP   X / Y"), (600, 2, "SIDE   X / Z")]:
        draw.text((x - 180, 15), label, fill="white")
        draw.line((x - 185, 215, x + 185, 215), fill="#425065")
        draw.line((x, 40, x, 390), fill="#425065")
        xy = [(x + int(p[0] * 270), 215 - int(p[axis] * 270)) for p in points]
        draw.line(xy, fill="#6cc7fa", width=6)
        for point in xy:
            draw.ellipse((point[0] - 5, point[1] - 5, point[0] + 5, point[1] + 5), fill="#eeeff2")
        u, v = xy[-1]
        draw.ellipse((u - 7, v - 7, u + 7, v + 7), fill="#fbb350")
    draw.text((20, 392), f"SIMULATION   /   TCP in orange   /   opening {opening:.1%}", fill="#fbb350")
    return np.asarray(image)
