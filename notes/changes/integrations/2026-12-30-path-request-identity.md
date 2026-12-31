# Forward the validated identity to whole-path adapters

## Purpose and main changes

An adapter forwarding a trajectory can now associate the device receipt with
the outer episode request. The service provides the validated identity to an
optional handler. Existing path adapters keep the original call signature.
There is no fallback dispatch if the selected handler raises.
Record the request and command identities on disk before handing a trajectory
to the remote host. Preserve partial and unknown execution in service replies.

## Files changed

| Repository path | Change |
|---|---|
| `uni_robot_agent/services/environment/backend.py` | Define an optional request-aware path backend |
| `uni_robot_agent/services/environment/primitive.py` | Select a single path handler |
| `uni_robot_agent/services/environment/service.py` | Forward request identity and preserve partial and unknown execution in outer receipts |
| `docs/integrations.md` | Document path receipt correlation |
| `tests/test_path_identity.py` | Check dispatch and absence of replays locally |
| `notes/changes/integrations/2026-12-30-path-request-identity.md` | Record this change |
| `uni_robot_agent/integrations/lerobot/remote_backend.py` | Build unambiguous IDs and record command intent |
| `uni_robot_agent/integrations/lerobot/server.py` | Flush the per-episode journal before dispatch |
| `docs/lerobot.md` | Document journal semantics and source installation |
| `notes/specs/integrations/lerobot.md` | Specify failed journal handling |
| `notes/specs/integrations/lerobot-remote.md` | Distinguish current APIs from proposals |
| `tests/test_device_link.py` | Cross-check both receipts and journal failures in separate processes |
