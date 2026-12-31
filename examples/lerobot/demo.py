"""Run a model-free SDK demonstration against a local or SSH-forwarded LeRobot simulator."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from scipy.spatial.transform import Rotation

from uni_robot_agent import Session, SessionConfig
from uni_robot_agent.integrations.lerobot.config import Station
from uni_robot_agent.integrations.lerobot.server import build_service
from uni_robot_agent.services.environment.routes import build_router
from uni_robot_agent.services.hosting import HttpServer, create_app


def exercise(session: Session, readonly: bool) -> None:
    def call(name: str, **arguments) -> dict:
        result = session.tools.call(name, arguments)
        if not result.success:
            raise RuntimeError(result.error or str(result.extra))
        return result.extra

    observation = call("capture_scene")
    ((arm, state),) = observation["state"]["arms"].items()
    pose = state["control_pose"]
    print(f"Arm {arm}, initial TCP in metres {pose['position']}")
    if readonly:
        return
    x, y, z = pose["position"]
    w, i, j, k = pose["quaternion"]
    rpy = Rotation.from_quat([i, j, k, w]).as_euler("xyz").tolist()
    move = call("move", targets=[{"arm": arm, "pose": [x + 0.015, y, z, *rpy]}], profile="precision")
    if not move["feedback"]["targets_reached"]:
        raise RuntimeError(move["feedback"])
    print("Moved TCP by 15 mm along world X")
    for name in ("grasp", "release"):
        output = call(name, targets=[{"arm": arm}])
        feedback = output["feedback"]["arms"][arm]
        if not feedback["opening_reached"]:
            raise RuntimeError(feedback)
        print(f"{name} measured opening {feedback['actual_gripper']}")
    call("hold", steps=2)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("station", nargs="?", choices=("openarm", "fake6", "readonly"), default="openarm")
    parser.add_argument("--ssh-host", help="Use a prepared simulation on this OpenSSH host")
    parser.add_argument("--env-url", help="Remote loopback URL (default http://127.0.0.1:18760)")
    parser.add_argument("--run-id", help="Episode ID from the remote probe")
    parser.add_argument(
        "--device-url",
        help="Use a local loopback RobotHost (http://127.0.0.1:PORT) via backend: remote",
    )
    args = parser.parse_args()
    if args.ssh_host and args.device_url:
        parser.error("--device-url cannot be combined with --ssh-host")
    if not args.ssh_host and (args.env_url or args.run_id):
        parser.error("Remote options require --ssh-host")
    station = Station.load(Path(__file__).with_name(f"{args.station}.yaml"))
    if args.device_url is not None:
        station = Station.model_validate(
            {**station.model_dump(), "backend": "remote", "device_url": args.device_url}
        )
    readonly = station.mode == "readonly"

    def run(url: str) -> None:
        config = SessionConfig(
            integration="lerobot",
            integration_options={
                "robot_id": station.robot_id,
                "ssh_host": args.ssh_host,
                "run_id": args.run_id,
            },
            tool_profile="readonly" if readonly else "direct",
            env_url=url,
            no_sam3=True,
            output_dir="runs",
        )
        with Session(config) as session:
            exercise(session, readonly)
            result = session.finish()
            print(f"Run saved in {result.session_dir}")
            if not result.accepted:
                raise RuntimeError(result.failure_category)

    if args.ssh_host:
        if not args.run_id:
            parser.error("Remote simulation requires --run-id from the probe")
        run(args.env_url or "http://127.0.0.1:18760")
        return
    with TemporaryDirectory() as tmp:
        service = build_service(station, Path(tmp) / "env", "Inspect the simulated arm.", "demo")
        host = HttpServer(create_app(build_router(service)))
        try:
            host.start_background()
            run(host.url)
        finally:
            host.stop()
            service.close()


if __name__ == "__main__":
    main()
