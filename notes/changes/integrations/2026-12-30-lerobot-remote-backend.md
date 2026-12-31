# LeRobot remote RobotHost backend

## Purpose and main changes

Add an explicit `backend: remote` mode to the `lerobot` integration so the
controller-side RUA environment service can drive a standalone simulated
`lerobot_robot_remote` `RobotHost` over IPv4 loopback HTTP (`127.0.0.1`) while
preserving `backend: local` and `mode: readonly` as defaults.

- Extend `Station` with `backend`, loopback-only `device_url` validation and
  optional `lease_ttl_ms` (100..30000 ms), plus `Planner(hz=...)` support for
  the host's advertised trajectory period.
- Add `RemoteBackend` wrapping `lerobot_robot_remote.RemoteClient` with strict
  identity, simulation-mode, capability, feature-unit and native-limit checks,
  single-submission whole-path execution with `expected_revision`, explicit
  lease acquisition with background renewal stopped in `close()`, explicit
  out-of-band `stop()`, and no-replay lost-reply handling.
- Implement `Adapter.step_path_for_request(command, identity)` while preserving
  direct `step_path(command)` calls, recording `command_id`, `boot_id`,
  `request_id` and remote receipt facts in `StepReceipt.diagnostics` and
  requiring `stop_confirmed` for completed and interrupted motions.
- Add `openarm_remote.yaml`, `fake6_remote.yaml`, `readonly_remote.yaml`,
  `--device-url` support in `examples/lerobot/demo.py` and `server.py`,
  operator documentation, engineering notes and offline integration tests.

## Files changed

| Repository path | Change |
|---|---|
| `uni_robot_agent/integrations/lerobot/config.py` | Add `backend`, loopback HTTP `device_url`, `lease_ttl_ms` and remote ID validation |
| `uni_robot_agent/integrations/lerobot/motion.py` | Parameterize `Planner` with advertised control frequency `hz` |
| `uni_robot_agent/integrations/lerobot/remote_backend.py` | Add `RemoteBackend` wrapping `RemoteClient`, manifest validation, lease renewal, stop and close |
| `uni_robot_agent/integrations/lerobot/adapter.py` | Integrate `backend: remote`, `step_path_for_request`, `stop()` and `StepReceipt` reconciliation |
| `uni_robot_agent/integrations/lerobot/server.py` | Support optional `--device-url` override and clean up adapter on startup failure |
| `examples/lerobot/openarm_remote.yaml` | Add OpenArm loopback `RobotHost` simulation station example |
| `examples/lerobot/fake6_remote.yaml` | Add Fake6 loopback `RobotHost` simulation station example |
| `examples/lerobot/readonly_remote.yaml` | Add read-only loopback `RobotHost` station example |
| `examples/lerobot/demo.py` | Add `--device-url` mode for exercising a loopback `RobotHost` |
| `docs/lerobot.md` | Document loopback `RobotHost` setup, examples and ownership boundaries |
| `notes/specs/integrations/lerobot.md` | Record `backend: remote` design, lease renewal and receipt contracts |
| `notes/specs/integrations/lerobot-remote.md` | Update implementation status for simulated loopback HTTP integration |
| `notes/changes/integrations/2026-12-30-lerobot-remote-backend.md` | Record this change |
| `tests/test_lerobot_remote_host.py` | Add local-only offline end-to-end and fault-injection tests for `openarm` and `fake6` |
