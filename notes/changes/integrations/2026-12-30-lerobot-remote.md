# LeRobot remote controller preparation

## Purpose and main changes

Connect an RUA controller to a prepared station over a session-owned SSH
forward. Inspect published state, RGB and receipts independently of the
session. Pin SSH control to a fresh simulated episode. Preserve pending request
identity across network failure. This change leaves CAN and physical execution
disabled and preserves direct HTTP for existing environments.

## Files changed

| Repository path | Change |
|---|---|
| `uni_robot_agent/services/environment/ssh.py` | Add validated OpenSSH forwarding and cleanup |
| `uni_robot_agent/services/environment/client.py` | Own optional tunnel and HTTP resources |
| `uni_robot_agent/services/http.py` | Support a Unix socket transport |
| `uni_robot_agent/integrations/prepared_episode.py` | Allow an integration to construct its environment client |
| `uni_robot_agent/integrations/lerobot/__init__.py` | Add SSH settings, admission checks and unresolved receipt metadata |
| `uni_robot_agent/integrations/lerobot/remote.py` | Add the GET-only probe and receipt CLI |
| `uni_robot_agent/artifacts/run.py` | Persist an unresolved request ID when available |
| `examples/lerobot/demo.py` | Exercise a prepared remote simulation |
| `docs/lerobot.md` | Document station setup, controller operation and peer API |
| `docs/integrations.md` | Link the remote workflow |
| `CHANGELOG.md` | Announce SSH and probe support |
| `notes/specs/integrations/lerobot.md` | Record transport and remote ownership boundaries |
| `notes/changes/integrations/2026-12-30-lerobot-remote.md` | Record this change |
| `tests/test_lerobot_remote.py` | Add local-only OpenSSH, failure, CLI and identity checks |
