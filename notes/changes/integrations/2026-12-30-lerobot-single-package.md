# Single remote robot distribution

## Purpose and main changes

Consolidate the proposed client, host and LeRobot registration in one
`lerobot_robot_remote` distribution maintained separately from the RUA fork.
Document the current fixture and keep the device backend as future work.
The existing RUA environment service and its users are unaffected.

## Files changed

| Repository path | Change |
|---|---|
| `notes/specs/integrations/lerobot-remote.md` | Revise package structure and installation contract |
| `notes/changes/integrations/2026-12-30-lerobot-single-package.md` | Record the design decision |
