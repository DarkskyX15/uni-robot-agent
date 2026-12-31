"""Serve one offline, single-arm LeRobot episode on loopback."""

from __future__ import annotations

import argparse
import json
import os
import uuid
from pathlib import Path

from .config import Station


def build_service(
    station: Station,
    output: Path,
    instruction: str,
    episode_id: str,
    *,
    remote_client=None,
):
    from uni_robot_agent.artifacts.store import ArtifactStore
    from uni_robot_agent.services.environment.contracts import EpisodeInfo
    from uni_robot_agent.services.environment.service import EnvironmentService

    from .adapter import Adapter

    adapter = Adapter(station, episode_id, remote_client=remote_client)
    info = EpisodeInfo(
        episode_id=episode_id,
        task=instruction,
        integration="lerobot",
        environment=adapter.description,
        metadata={"instruction": instruction},
        capabilities=["published_observations"] + (["path"] if station.mode == "simulate" else []),
    )
    try:
        output.mkdir(parents=True, exist_ok=False)
        (output / "station.json").write_text(station.model_dump_json(indent=2) + "\n", encoding="utf-8")
        if adapter.remote is not None:
            def record_submission(entry: dict) -> None:
                # Persist correlation before the device can acknowledge or execute the command.
                with (output / "device_commands.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(entry, allow_nan=False) + "\n")
                    stream.flush()
                    os.fsync(stream.fileno())

            adapter.remote.record_submission = record_submission
        service = EnvironmentService(adapter, info, ArtifactStore(output / "artifacts"))
    except BaseException:
        adapter.close()
        raise
    try:
        service.initialize()
    except BaseException:
        service.close()
        raise
    return service


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="Offline station YAML")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--instruction", default="Inspect the simulated arm.")
    parser.add_argument("--port", type=int, default=18760)
    parser.add_argument("--device-url", help="Override loopback RobotHost URL for a remote station config")
    args = parser.parse_args()

    from uni_robot_agent.services.environment.routes import build_router
    from uni_robot_agent.services.hosting import create_app, serve

    station = Station.load(args.config)
    if args.device_url is not None:
        station = Station.model_validate({**station.model_dump(), "device_url": args.device_url})
    service = build_service(station, args.output_dir, args.instruction, uuid.uuid4().hex)
    try:
        serve(create_app(build_router(service)), host="127.0.0.1", port=args.port)
    finally:
        service.close()


if __name__ == "__main__":
    main()
