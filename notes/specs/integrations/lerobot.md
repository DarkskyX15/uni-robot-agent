# Offline LeRobot arm integration

The [operator guide](../../../docs/lerobot.md) describes the public interface.
The CLI and SDK select a prepared environment by URL and expected robot ID.
The station owns the robot profile and motion mode. The agent registers shared
tool modules after validating the environment identity and simulation flags.

## Data and ownership

- The profile maps ordered URDF joint names to scalar LeRobot features.
  Model radians equal direction times native angle in radians plus offset.
  Gripper endpoints map linearly to 0 closed and 1 open. Every position action
  must be mapped. Observations can carry additional features.
- A single in-memory follower owns simulated joint positions. The bridge
  separates requested and applied targets from readback. The adapter owns
  the command version and simulated tick count. EnvironmentService owns
  request identity, sequence, snapshot publication and receipt lookup.
  PreparedEpisodeSession mirrors acknowledged state.
- Poses refer to the fixed URDF grasp frame in world metres. The URDF root
  transform is supplied by the station. The local solver uses world-space
  positional and rotation-vector errors and a damped geometric Jacobian.
- A whole path is preflighted before dispatch. The arm model, gripper and
  configured world boxes determine collision validity. Each accepted sample
  advances one tick. An unsuccessful plan leaves the version and ticks unchanged.
  Lost acknowledgements latch a block until the episode ends. There is no grader.

## Extension boundaries

Only simulation is admitted. Keep LeRobot SDK and device lifecycle code out
of agent imports. A device implementation needs verified feedback freshness,
independent stop and ownership contracts before it can be admitted. Preserve
the single service and episode projection. Multi-arm synchronization, contact
physics, camera calibration and policy inference are outside this release.

## Remote controller

The controller uses the same environment HTTP contract locally and remotely.
When `ssh_host` is set, the environment client owns an OpenSSH process and
private Unix socket targeting the station's IPv4 loopback port. Close HTTP
before tearing down the tunnel. Do not retry writes on a replacement connection.
Offline validation performs no I/O. The SSH control session requires an expected
episode ID, a fresh active episode and the expected robot ID. Physical tool
sessions remain disabled. The separate GET-only probe can inspect previously
published state, RGB artifacts and receipts without consuming an episode.
Unresolved network writes expose a pending request ID in the run result.

SSH identifies the host. The episode protocol still relies on one designated
writer and a trusted station. The client has no hardware control lease,
device watchdog or proof of sensor freshness. See the
[remote guide](../../../docs/lerobot.md#connect-rua-to-a-remote-station-over-ssh).

## Remote device backend (`backend: remote`)

An explicit station setting `backend: remote` with loopback-only
`device_url: http://127.0.0.1:PORT` connects the controller-side `Adapter` to
an external simulated `lerobot_robot_remote` `RobotHost` through `RemoteClient`.
The default station configuration remains `backend: local` and `mode: readonly`.

- `RemoteBackend` is imported lazily only when `backend == "remote"`, keeping
  agent CLI validation and offline checks free of device runtime imports.
- On startup it validates `version == 1`, `robot_id`, `boot_id`, `mode == "simulate"`,
  `profile`, `period_ms`, capabilities (`observe`, plus `trajectory` and `stop`
  when `mode == "simulate"`), and exact native feature names, dtypes and units
  (`degree` for OpenArm; `radian` arm joints and `fraction` opening for Fake6).
- RUA retains FK, IK, collision checking and whole-path planning at the host's
  advertised control frequency. Each `PathCommand` is encoded via
  `FeatureMapper.encode`, checked against `max_points` and native limits, and
  submitted once with `expected_revision` and a valid `command_id` derived from
  the service's `RequestIdentity` via `step_path_for_request` (or generated when
  `step_path` is called directly). The `command_id`, `boot_id` and `request_id`
  mapping is recorded in `StepReceipt.diagnostics` and the command journal.
  The service flushes `device_commands.jsonl` to disk before submission and
  rejects the step if the write fails. Never store lease tokens in this file.
  A partial or unknown device outcome retains that status in the outer reply.
- In `mode: simulate`, `RemoteBackend` acquires an exclusive control lease and
  runs a daemon renewal thread so long planner turns do not expire the lease;
  `close()` stops and joins the renewal thread before sending an explicit stop
  for any active command, releasing the lease and disconnecting. Lost replies
  or unconfirmed stops latch `blocked` and `requires_operator_recovery=True`
  without replaying motion. `mode: readonly` acquires no lease.

## Standalone device API design

See [RobotHost and RemoteRobot design](lerobot-remote.md) for the broader
multi-transport protocol design and hardware validation gates. Physical
hardware remains excluded from this adapter.
