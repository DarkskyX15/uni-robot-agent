# Proposal for a standalone LeRobot RobotHost and RemoteRobot

**Status** Simulated loopback HTTP integration implemented, 2026-12-30. The
separate `lerobot_robot_remote` repository provides the simulated `RobotHost`,
`RemoteClient`, plugin and transports, and the RUA `lerobot` adapter now
supports an explicit `backend: remote` loopback HTTP mode for `openarm` and
`fake6` simulation (keeping `backend: local` and `mode: readonly` as defaults,
and leaving the existing SSH environment workflow unchanged). Physical hardware
admission remains future work gated on the validation stages below.

For current commands, see the [offline workflow](../../../docs/lerobot.md#connect-the-environment-service-to-a-loopback-robothost).
The rest of this document includes proposed hardware, media and authenticated
transport extensions. The plugin repository's `notes/specs/remote/plugin.md`
defines the implemented v1 wire format. The simulator uses JSON position
samples, in-memory host receipts and a development-only local transport.
It has no camera, hardware authentication or cross-restart reconciliation.

## Decision and scope

Maintain two repositories, the RUA fork and `lerobot_robot_remote`. The latter
publishes one distribution containing RobotHost, RemoteClient, RemoteRobot
and the shared device protocol. It has no RUA dependency. Keep the basic
client usable without the upstream LeRobot runtime or device drivers.

The first deployment is one host process per single position-controlled arm,
one optional gripper, zero or more RGB cameras, multiple authorized readers
and at most one authorized writer. Validate the design with simulated OpenArm
and Fake6 before admitting physical hardware. Velocity, effort, bases, dual-arm
synchronization, continuous teleoperation and policy streaming need separate
control contracts. An unrecognized action schema fails closed.

## Packaging and LeRobot discovery

Use `lerobot_robot_remote` for the repository, distribution and import name.
The single source tree lives under `src/lerobot_robot_remote/`. Install the
checkout with `python -m pip install -e .` for the basic client and simulated
host. Use `python -m pip install -e '.[lerobot]'` to include LeRobot 0.7.
When LeRobot is installed, the same package exports `RemoteRobotConfig` and
`RemoteRobot` at its root. RUA can consume `RemoteClient` directly.

Follow the [v0.7.0 plugin conventions](https://huggingface.co/docs/lerobot/v0.7.0/en/integrate_hardware).
The [discovery code](https://github.com/huggingface/lerobot/blob/v0.7.0/src/lerobot/utils/import_utils.py)
checks installed distribution names, then imports matching modules. A plugin
subdirectory or an extra on the core distribution alone will not register
a robot. Verify the wheel's installed metadata name, imports and automatic
discovery in a clean environment, including editable installs. Register the
config with `RobotConfig.register_subclass("remote")` and test construction
via `make_robot_from_config` for the proposed `--robot.type=remote`.

The plugin uses the package’s own device client. Plugin import and feature
inspection never start a process or touch a device. Keep the plugin read-only
by default. For upstream loops that call only `connect` and `send_action`,
an explicit writer configuration can request a lease on the first action.
Require the same host permissions and local readiness as the explicit writer
API. Verify CLI support per workflow before advertising compatibility.

## Boundaries

```text
Controller computer                                  Device computer
RUA tools and executor
  -> existing RUA EnvironmentService
  -> LeRobot environment backend
  -> FK, IK, path planning, FeatureMapper
  -> RemoteClient        ===== device API =====>  RobotHost
                                                     -> device owner
Other Python clients ------ same device API -------->  -> local timed executor
                                                     -> LeRobot Robot / driver
                                                     -> camera workers
```

The existing [SSH workflow](../../../docs/lerobot.md#connect-rua-to-a-remote-station-over-ssh)
forwards the RUA environment API. Keep it as a supported deployment. In the
new deployment the RUA environment service runs **on the controller** and
uses the device API over a separate connection. Its existing episode URL
continues to work for the planner. The device URL is a backend setting.
Never pass a RobotHost URL as the planner's environment URL.

| Owner | Authority |
|---|---|
| RUA | Task, prompt, model tools, episode identity, budgets, snapshots, tool feedback and finalization |
| RUA LeRobot backend | Convert a world-frame grasp pose into timed native position samples. Use the current URDF, station geometry and bounded planning. Compare final readback to the requested goal. |
| RemoteRobot | Validate the peer and feature manifest, manage connection and lease, correlate commands and receipts, expose typed observations and errors |
| RobotHost | Own the device, authorize readers/writer, validate start state and the full trajectory, enforce local limits, dispatch on a local clock, monitor feedback, stop and record results |
| Device binding | Open and close the driver, expose unit and freshness evidence, implement commissioned hold, stop and recovery for the particular hardware |

A persistent host may span multiple RUA episodes. Ending a RUA episode releases
its control lease. It cannot terminate a shared host or reset the arm. No task text,
tool names, RUA episode objects or grading run on the device.

## Two client interfaces

The [upstream Robot API](https://huggingface.co/docs/lerobot/v0.7.0/en/api/robots)
defines the feature dictionaries and the meaning of an action return value.
The basic client supports the position subset used by the current
[bridge](../../../uni_robot_agent/integrations/lerobot/bridge.py). The optional
plugin must additionally implement the upstream configuration, calibration
status, lifecycle and pre-connect feature properties. A local pinned manifest,
exported during provisioning, supplies those properties without device I/O.
A new installation can read the live manifest in an explicit discovery step.
Fail on mismatch at connection.

| Call | Contract |
|---|---|
| `connect()` | Authenticate and validate the peer. Enter observation mode. No device initialization, calibration, torque enable or lease acquisition. |
| `observation_features`, `action_features` | Reconstruct LeRobot Python feature types and image shapes from the manifest. |
| `get_observation()` | Return a flat native LeRobot dictionary and decoded camera arrays. Raise when required evidence is stale or absent. |
| `send_action(action)` | Only with an explicit lease and single-target capability. Validate a complete target through the same execution path as a trajectory. Return the applied target after acknowledgement, raise on unknown outcome. No network servo guarantee. |
| `disconnect()` | Relinquish control through the local stop policy, close transport. Loss of the response leaves the stop unconfirmed. |
| Plugin `connect(calibrate=True)`, `calibrate()`, `configure()` | Check the existing host calibration on connect. Fail if calibration is required. Changes are local operator actions and remote mutators raise an unsupported-operation error. |

Extended calls preserve evidence that does not fit in a flat feature dictionary.
A controller can submit a planned series of complete native targets to a
writable simulator. The caller supplies planning, IDs and the journal.

```python
robot = RemoteClient(endpoint, robot_id="openarm_01")
robot.connect()
try:
    robot.acquire_control()
    start = robot.observe()
    trajectory = planner.plan(start["state"], goal)
    command_id = new_command_id()
    save_pending(command_id, start["boot_id"])
    receipt = robot.submit_trajectory(command_id, trajectory, start["revision"])
    if receipt["status"] == "running":
        receipt = robot.wait_for_receipt(command_id, timeout_s=timeout)
finally:
    robot.disconnect()
```

The client also exposes `get_receipt(command_id)` and `stop(command_id)`.
An independent stop channel for physical use remains a proposed extension.

## Deployment and latency

RUA can run on the same computer as RobotHost. Keep the device worker in
its own process and the model service wherever inference is available. Use
two separate endpoints when the planner also runs locally.

```text
RUA planner -> 127.0.0.1:18760  RUA environment and motion planner
                                    -> RemoteClient
                                    -> 127.0.0.1:18770  RobotHost -> simulator
```

These are the default loopback ports. Same-host loopback
removes the external network hop on the device path. It leaves model latency,
sampling, queues, encoding, copying, planning and scheduling in the budget.

| Deployment | Device connection | Lifetime |
|---|---|---|
| Same machine, default | HTTP to IPv4 loopback | Independent shared host, multiple readers |
| Same machine, POSIX option | HTTP over a private Unix domain socket | Independent shared host, filesystem access controls |
| Two machines | HTTP via SSH forwarding to the station loopback listener | Independent shared host, tunnel owned by client |
| Single-client simulation or CI | Framed stdin/stdout pipes | Client starts and supervises one private simulator per connection |

Local service access still requires authorization. For shared listeners use
separate reader and controller credentials scoped to a device. Keep credentials
outside prompts, logs and URLs. The standalone client can use an externally
forwarded connection without importing RUA. SSH identifies the station and
the device service authorizes operations. Never change transport automatically
after a connection failure.

## Exchangeable transport and encoding

Keep the domain contract independent of HTTP methods, stream framing and
compression. One command ID denotes the same validated operation under every
encoding. Map typed calls onto a shared host dispatcher with the following
independent choices on each side.

| Layer | Responsibility | Initial option and extensions |
|---|---|---|
| Device protocol | Typed operations, units, identity, authorization, lease, deadlines, receipts | Versioned v1 semantics shared by all bindings |
| Message codec | Serialize structured values without losing numeric fidelity | JSON first, optional MessagePack later |
| Compression | Lossless compression of serialized structured messages | Identity first, optional Zstandard above a measured threshold |
| Media codec | Encode immutable RGB buffers separately from state | Binary raw RGB or PNG, explicit opt-in JPEG for suitable consumers |
| Binding and transport | Route operations, frame payloads, enforce timeouts and backpressure | HTTP over TCP or Unix sockets, length-prefixed stdio for an owned simulator |

Implementation sketch for configuration, with one selection per layer.

```yaml
device:
  transport: http
  endpoint: http://127.0.0.1:18770
  codec: json
  compression: identity
  rgb: png
```

Use a bounded, uncompressed JSON discovery exchange on every binding. It
advertises protocol revisions, codec lists, maximum encoded and decoded sizes,
frame limits and available channels. Select an intersection before acquiring
control. If a required option is missing, fail before any write. Use explicit
codec and compression identifiers per payload. Reject invalid lengths, unknown
encodings and oversized decompressed output before dispatch. Correlate retries
and detect conflicting IDs against the validated logical payload, independent
of compressed bytes, object key order and transport request IDs.

Keep small heartbeats, stops and receipts uncompressed. Benchmark large
trajectories before enabling compression. Avoid compressing JPEG or PNG twice.
Never apply lossy compression to control or measurement data. Fetch camera
frames separately and keep their queues bounded. Preserve the observation ID,
frame timestamp, dimensions, sample type and encoding. Depth requires its own
lossless format and units before support can be declared.

### Stdio binding

Start a dedicated child with a configured argument vector and no shell.
Use stdin for requests, stdout exclusively for protocol frames and stderr for
logging. Drain both outputs concurrently. A frame begins with a four-byte
unsigned big-endian JSON header length, followed by the bounded UTF-8 header
and exactly the declared number of binary payload bytes. The header carries
version, message type, request ID, operation, payload length, codec and
compression. Associate responses by request ID. Retain separate durable
command IDs. Handle partial and coalesced reads and reject truncated frames.

A reader loop must not wait for motion completion. Separate admission from
execution, prioritize stop and renewal, bound frame sizes and avoid large
inline images. A single pipe can still block behind an earlier write. Start
with simulation only. Physical admission would require independent stop
capacity, verified backpressure behavior and local fail-safe supervision.
On EOF or child loss invalidate the lease, trigger the local intervention
policy on the surviving side and report any unsettled command as unknown.
Do not infer a confirmed stop from child exit or restart to replay a command.
Only the owner may shut down its private simulation child.

### Latency validation

Measure loopback HTTP with keep-alive first. Compare the same workload with
HTTP over a Unix socket and framed stdio. Separate state-only reads, reads
with RGB, trajectory admission, completed motion and stop acknowledgement.
Report p50, p95, p99, CPU, bytes per exchange, observation age and local
dispatch jitter, including concurrent image transfers and a slow consumer.
Use same-clock spans per process. Separate LLM and camera time from device RPC.
Keep the local trajectory worker independent of transport and model response
time. Select codecs and defaults from measurements, with no speed ranking
assumed for stdio or Unix sockets.

## Device API v1

The table defines the HTTP binding. Stdio maps the same operations to
request frames and uses the same admission, receipt and failure semantics.

| Endpoint under `/v1` | Semantics |
|---|---|
| `GET /robot` | Protocol major/minor, robot ID and type, host boot ID, mode, feature manifest, calibration revision, limits, capabilities and health |
| `GET /observations/latest` | Immutable measured state, snapshot ID, host sample times, per-source validity and image references. Readers never command a device refresh. |
| `GET /frames/{frame_id}` | Retrieve the exact immutable RGB frame. Expired IDs return an explicit error. |
| `POST /leases` | Acquire one bounded writer lease after authorization and local readiness checks. Conflicting writers receive a conflict. |
| `POST /leases/{id}/renew`, `DELETE /leases/{id}` | Renew or release the current lease. Expired leases cannot be renewed. |
| `POST /commands` | Accept one complete position target or timed sequence, validate, record and return a command ID. HTTP 202 means admitted only. |
| `GET /commands/{command_id}` | Read progress or a terminal receipt, including across a client reconnect. |
| `POST /stops` | Interrupt a matching command via a separate path that bypasses the motion queue. Return a stop request ID. |
| `GET /stops/{id}` | Retrieve stop evidence or an explicit unconfirmed result. |

All writes name the robot and boot ID. Control requests carry the lease ID
and a host-issued increasing lease generation. A new generation fences out
delayed requests from former owners. Stop authorization is independent of
normal command sequencing, and a locally authorized intervention always
takes precedence. Local hardware emergency stop remains independent of HTTP.

### Manifest and observations

- Each scalar declares its stable feature name, data type, role, native unit,
  bounds and control mode. Each camera declares name, encoding, dimensions,
  channel order and any calibration revision. Include a canonical vector order
  for compact trajectories. Reject missing, unknown, duplicated or nonfinite
  targets. Compare robot identity, expected mode, manifest revision, calibration
  revision and capabilities before granting control.
- The initial OpenArm fixture has `joint_1.pos` through `joint_7.pos` and
  `gripper.pos` in degrees. Fake6 uses its own named radian features and a
  normalized gripper. RUA performs unit, direction, offset and opening conversion
  once. Real limits and gripper endpoints come from commissioning.
- Separate `snapshot_id`, which identifies one observation, from
  `command_revision`, which tracks admitted motion. Sampling an idle arm
  must not invalidate a plan simply because another observation was published.
  Validate the referenced snapshot against the latest measurement and a
  host-defined age and drift bound immediately before dispatch.
- Report timestamps from actual source updates, per-joint validity, age and
  camera skew. Use host monotonic time within a boot. Never compare monotonic
  clocks across computers. An unavailable or stale source stays explicit.
  Use bounded frame retention and fetch images on demand without blocking
  the motor loop. Skip image requests during joint-only planning.

### Whole trajectory

A command includes a client-assigned command ID, lease generation, increasing
sequence, robot and boot IDs, manifest and calibration revisions, start
snapshot ID, expected command revision and a bounded validity window relative
to the host's start snapshot. Clock and queue delay count against that window.
The body contains an ordered list of named channels and finite position
samples at strictly increasing offsets from local start. The first sample
at zero must match the measured start within commissioned tolerances.

For the first version require samples at the host's advertised period,
an explicit maximum point count and duration, and no implicit resampling.
The host can reject unsupported cadence. The current simulator's 50 Hz is
only a test fixture. Preflight all samples, start and end transitions and
the selected interpolation policy against the host's independent position,
velocity, acceleration and workspace constraints. Reject unsupported safety
requirements. Never silently truncate or clip a planned path. If the driver
changes a target unexpectedly, interrupt and report the actual sent values.

Only one in-flight motion is admitted. A dedicated local worker executes
against monotonic deadlines. A late tick beyond policy triggers the configured
stop procedure. Never send a burst to catch up. Heartbeat, observation serving
and stop requests remain responsive while motion is running. A stalled driver
requires a separate controller or hardware watchdog. Choose timing budgets,
stop behavior and tolerances per device through commissioning.

## Ownership, failure and recovery

1. Start in simulation or observation mode. Physical writes require a locally
   enabled device profile, valid calibration, fresh feedback, an operational
   stop path and a live exclusive writer lease. A network client cannot switch
   the host into hardware mode. Deny a second process ownership of the same
   device at the driver boundary.
2. Bind each command to its original identity and immutable payload. Journal
   admission before the first possible output. Duplicate IDs with equal
   payloads return the existing record. A changed payload under the same ID
   fails. No automatic mutation retries or queued offline commands.
3. Track `admitted -> running -> completed | interrupted | unknown`.
   A rejection before output records `rejected`. Store the executed sample
   count, requested and applied targets, measured end state, reason, last
   valid sample, `stop_confirmed` and `requires_operator_recovery`. Distinguish
   zero, partial, full and unknown execution. Motion completion alone says
   nothing about grasped objects or task success.
4. On a lost reply, block further writes and query the original ID. A missing
   receipt is inconclusive. Persist terminal records and advertise retention.
   Restart creates a new boot ID, invalidates leases and marks unfinished
   records unknown. Old receipts remain queryable by original identity.
   Never resume a path after restart.
5. Lease expiry, stale motor evidence, deadline violations, operator stop or
   tracking faults trigger local intervention. Close admission immediately.
   Verify stopping from independent feedback before granting a new writer.
   Unconfirmed stop or unknown motion latches a fault for local recovery.
   A universal torque-off policy is inappropriate for a gravity-loaded arm.
   A software stop acknowledgement alone cannot establish physical safety.

## RUA integration and migration

Keep the current simulated workflow and existing `--ssh-host` meaning intact.
The station backend `remote` selects a RobotHost connection from the
controller-side environment configuration. Keep device credentials out of the
planner. Do not expose new tools to the model.

- Put the typed device client behind a service binding. The integration owns
  station configuration, arm mapping, FK, IK and collision preflight. The
  existing [planner](../../../uni_robot_agent/integrations/lerobot/motion.py)
  uses the host period and the preflight observation. The current
  [simulator loop](../../../uni_robot_agent/integrations/lerobot/adapter.py)
  stays local. Never replace FakeRobot in that loop with network calls.
- Map one RUA `PathCommand` to one remote trajectory. Carry the original RUA
  request identity through the service to the binding. Persist its mapping
  to the device command ID and boot ID before submission. The service calls
  `step_path_for_request(command, identity)` for adapters that support it.
  Local callers can still call `step_path(command)` directly.
- Preserve both receipts. RUA owns episode sequencing and tool outcomes.
  RobotHost owns actual dispatch and stop evidence. If the host is unreachable,
  querying only the outer RUA receipt cannot prove device completion. Reconcile
  the inner receipt first. Propagate unresolved state to the outer result,
  block writes and persist both IDs for later inspection.
- Keep physical tool sessions disabled in the current simulator integration.
  A later hardware-specific admission path needs truthful physical flags,
  calibrated prompts, device feedback, exclusive control and independent stop.
  Add a stop path that can bypass a blocked RUA motion request as well as the
  host queue. Do not route stop through a normal sequential tool call.

## OpenArm validation gates

| Stage | Evidence before proceeding |
|---|---|
| 0. Plugin and transport | Test automatic plugin discovery from an installed wheel and editable package. Run the same fake-driver contract on every enabled binding. Verify logical command identity across codecs, oversized and truncated input rejection, blocked output, EOF, heartbeat and stop behavior. |
| 1. Protocol and fake drivers | Separate processes, no RUA installed on host. OpenArm and Fake6 round-trip feature types, opening and units. Mismatch, stale snapshots and second writer rejected. |
| 2. RUA simulation | Existing capture, 15 mm simulated translation, close, open and hold. Exactly one trajectory submission per motion. Verify measured pose and sample count. |
| 3. Fault injection | Drop a reply before and after dispatch, expire a lease, stop during a blocked request, restart mid-motion, replay an old writer, lose a frame or joint update. Verify no duplicate output and no unconfirmed success. |
| 4. Passive hardware observation | Prove no calibration, motor configuration, enable or movement commands. Verify fresh source timestamps and distinguish dropped CAN frames from a stationary arm. |
| 5. Supervised hardware commissioning | Independently validate local stop and watchdog, ownership, calibration, limits and measured settling. Only then consider enabling a bounded motion profile. |

The [LeKiwi host](https://github.com/huggingface/lerobot/blob/v0.7.0/src/lerobot/robots/lekiwi/lekiwi_host.py)
illustrates the host/client split and a base-specific watchdog. OpenArm needs
its own intervention policy. In LeRobot v0.7.0 the
[OpenArm follower](https://github.com/huggingface/lerobot/blob/v0.7.0/src/lerobot/robots/openarm_follower/openarm_follower.py)
configures motors and enables torque during connection. The
[Damiao bus](https://github.com/huggingface/lerobot/blob/v0.7.0/src/lerobot/motors/damiao/damiao.py)
can return cached motor states. Passive observation needs a separate validated
path and source-update evidence. A standard follower connection cannot serve
as the passive test.
