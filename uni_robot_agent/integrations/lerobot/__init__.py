"""Agent-side registration for explicitly identified, simulated LeRobot arms."""

from dataclasses import replace

from uni_robot_agent.integrations.base import EpisodeOutcome
from uni_robot_agent.integrations.episode_tools import (
    EPISODE_MODULE,
    SCENE_MODULE,
    SKILLS_MODULE,
)
from uni_robot_agent.integrations.gripper import (
    CLEAN_TOOLS,
    DIRECT_TOOLS,
    GripperOptions,
    add_gripper_cli_args,
    build_gripper_spec,
    validate_gripper_cli,
)
from uni_robot_agent.integrations.prepared_episode import PreparedEpisodeSession
from uni_robot_agent.services.environment.client import (
    EnvironmentClient,
    EnvironmentRequestError,
    ExecutionUncertain,
)
from uni_robot_agent.services.environment.contracts import EpisodeInfo
from uni_robot_agent.services.environment.ssh import validate_forward


class LeRobotOptions(GripperOptions):
    robot_id: str
    ssh_host: str | None = None


def add_cli_args(parser):
    add_gripper_cli_args(parser)
    parser.add_argument("--ssh-host", help="OpenSSH host alias for the remote loopback --env-url")
    parser.add_argument("--robot-id", required=True, help="Expected simulated LeRobot identity")


def validate_cli(args):
    validate_gripper_cli(args)
    if args.ssh_host is not None:
        validate_forward(args.ssh_host, args.env_url)
        if not args.run_id or not args.run_id.strip():
            raise ValueError("Use the LeRobot remote probe and pin --run-id for an SSH session")
    if not args.robot_id.strip():
        raise ValueError("A nonempty --robot-id is required")
    if args.action_model_url or args.action_profile != "direct":
        raise ValueError("The LeRobot simulator does not provide an actor binding")


def validate_peer(info: EpisodeInfo, robot_id: str) -> None:
    if (
        not isinstance(info, EpisodeInfo)
        or info.integration != "lerobot"
        or info.environment.metadata.get("robot_id") != robot_id
        or not robot_id.strip()
    ):
        raise ValueError("Expected the configured LeRobot device")
    metadata = info.environment.metadata
    if not (
        type(metadata.get("simulation")) is bool
        and type(metadata.get("physical_hardware")) is bool
        and metadata["simulation"] != metadata["physical_hardware"]
    ):
        raise ValueError("Ambiguous LeRobot device type")


def validate_episode(session: PreparedEpisodeSession) -> None:
    info = session.episode.description
    validate_peer(info, session.args.robot_id)
    metadata = info.environment.metadata
    if not metadata["simulation"]:
        raise ValueError("LeRobot control sessions support simulation only")
    if info.lifecycle != "active" or (session.args.ssh_host and info.next_sequence != 1):
        raise ValueError("LeRobot control requires a fresh active episode")
    if session.episode.latest_snapshot.get("episode_id") != info.episode_id:
        raise ValueError("Initial snapshot belongs to another episode")
    if metadata.get("motion_execution") != "wholepath" or "published_observations" not in info.capabilities:
        raise ValueError("Expected a LeRobot whole-path service with published observations")
    if session.args.tool_profile != "readonly" and (
        "path" not in info.capabilities or metadata.get("execute") is not True
    ):
        raise ValueError("Observation-only service requires --tool-profile readonly")


class SimulationSession(PreparedEpisodeSession):
    def create_environment_client(self) -> EnvironmentClient:
        return EnvironmentClient(self.args.env_url, tracer=self.context.tracer, ssh_host=self.args.ssh_host)

    def finalize(self, *, agent_result, error):
        try:
            outcome = super().finalize(agent_result=agent_result, error=error)
        except (ExecutionUncertain, EnvironmentRequestError):
            # The final POST can lose its reply after all motion receipts have settled.
            if not self.episode.env.uncertain:
                raise
            outcome = EpisodeOutcome(success=None, accepted=False, metadata={"execution_uncertain": True})
        if outcome.metadata.get("execution_uncertain"):
            self.result = replace(
                outcome,
                accepted=False,
                retryable=False,
                failure_category="execution_uncertain",
                metadata={
                    **outcome.metadata,
                    "pending_request_id": self.episode.env.pending_request_id,
                },
            )
        elif not error and not getattr(agent_result, "error", None):
            # This simulator has no evaluator. A normal finish has no failure category either.
            self.result = replace(outcome, failure_category=None)
        return self.result


def create_session(context):
    return SimulationSession(context, validate_episode=validate_episode)


def get_integration_spec():
    from . import prompt  # noqa: F401 - register without importing the native runtime.

    spec = build_gripper_spec(
        name="lerobot",
        create_session=create_session,
        config_model=LeRobotOptions,
        add_cli_args=add_cli_args,
        validate_cli=validate_cli,
        tool_profiles={
            "readonly": (SKILLS_MODULE, SCENE_MODULE, EPISODE_MODULE),
            "direct": DIRECT_TOOLS,
            "clean": CLEAN_TOOLS,
        },
    )
    return replace(spec, debug_modules=(), allow_automatic_retry=False, execution_mode="replanning")
