"""Inspect a prepared LeRobot peer via GET only, outside the episode lifecycle."""

from __future__ import annotations

import argparse
import json
from contextlib import closing
from pathlib import Path

import httpx

from uni_robot_agent.artifacts.store import ArtifactStore
from uni_robot_agent.services.environment.client import EnvironmentClient
from uni_robot_agent.services.environment.contracts import (
    EnvironmentState,
    RequestIdentity,
)

from . import validate_peer


def inspect_peer(
    client: EnvironmentClient,
    robot_id: str,
    *,
    run_id: str | None = None,
    request_id: str | None = None,
    images: Path | None = None,
) -> dict:
    """Inspect a published snapshot or recover an existing receipt without a write."""
    if request_id is not None and not run_id:
        raise ValueError("Receipt lookup requires --run-id")
    info = client.connect()
    validate_peer(info, robot_id)
    if run_id is not None and run_id != info.episode_id:
        raise ValueError("Unexpected LeRobot episode ID")
    if request_id is not None:
        receipt = client.request_status(request_id)
        identity = RequestIdentity.model_validate(receipt["identity"])
        if identity.request_id != request_id or identity.episode_id != run_id:
            raise ValueError("Unexpected receipt identity")
        if receipt.get("status") not in {"running", "completed", "failed"}:
            raise ValueError("Unknown receipt status")
        result = receipt.get("result")
        if (
            isinstance(result, dict)
            and "identity" in result
            and RequestIdentity.model_validate(result["identity"]) != identity
        ):
            raise ValueError("Inconsistent action reply identity")
        return receipt

    snapshot = client.latest_snapshot()
    if snapshot["episode_id"] != info.episode_id:
        raise ValueError("Snapshot belongs to another episode")
    state = EnvironmentState.model_validate(snapshot["state"])
    if state.state_version != snapshot["state_version"]:
        raise ValueError("Inconsistent snapshot state version")
    if set(state.arms) != {arm.name for arm in info.environment.arms}:
        raise ValueError("Snapshot arms do not match environment")
    metadata = info.environment.metadata
    report = {
        "robot_id": robot_id,
        "episode_id": info.episode_id,
        "lifecycle": info.lifecycle,
        "next_sequence": info.next_sequence,
        "profile": metadata.get("profile"),
        "simulation": metadata["simulation"],
        "physical_hardware": metadata["physical_hardware"],
        "capabilities": info.capabilities,
        "snapshot_id": snapshot["snapshot_id"],
        "captured_at": snapshot["captured_at"],
        "arm_descriptions": [arm.model_dump(mode="json") for arm in info.environment.arms],
        "snapshot_version_matches": not snapshot.get("publication_error")
        and state.state_version == snapshot.get("source_current_state_version"),
        "publication_error": snapshot.get("publication_error"),
        "state": state.model_dump(mode="json"),
        "cameras": list(snapshot["cameras"]),
    }
    if images is not None:
        with closing(ArtifactStore(images)) as store:
            mirror = client.attach_artifact_store(store)
            report["images"] = {
                name: str(mirror.local_path(frame["rgb"])) for name, frame in snapshot["cameras"].items()
            }
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-id", required=True)
    parser.add_argument("--env-url", default="http://127.0.0.1:18760")
    parser.add_argument("--ssh-host", help="SSH alias for the machine running the episode service")
    parser.add_argument("--run-id", help="Expected episode ID")
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--request-id", help="Read the receipt of an existing request")
    options.add_argument("--images", type=Path, help="Mirror the published RGB frames locally")
    args = parser.parse_args()
    try:
        with closing(EnvironmentClient(args.env_url, ssh_host=args.ssh_host, timeout_s=10)) as client:
            report = inspect_peer(
                client, args.robot_id, run_id=args.run_id, request_id=args.request_id, images=args.images
            )
    except (ValueError, KeyError, OSError, RuntimeError, httpx.HTTPError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
