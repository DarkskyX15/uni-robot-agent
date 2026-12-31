# Standalone LeRobot device host design

## Purpose and main changes

Define the proposed boundary between a standalone LeRobot device host,
a Python remote client and the RUA controller. Document observation and
motion contracts, failure recovery and OpenArm validation gates. Specify
LeRobot plugin discovery, local and remote deployment, replaceable codecs,
compression and transport bindings, and simulation-only stdio. This is
a design proposal only. Existing executables and deployment stay unchanged.

## Files changed

| Repository path | Change |
|---|---|
| `notes/specs/integrations/lerobot-remote.md` | Add RobotHost and RemoteRobot design proposal |
| `notes/specs/integrations/lerobot.md` | Link the proposal from the current contract |
| `notes/changes/integrations/2026-12-30-lerobot-remote-design.md` | Record design scope |
