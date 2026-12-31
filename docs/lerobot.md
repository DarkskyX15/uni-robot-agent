# LeRobot arm simulation

Use `--integration lerobot` for an offline, single-arm kinematic episode. The
`openarm` profile uses the [OpenArm 2.0 right arm and pinch gripper](../uni_robot_agent/integrations/lerobot/SOURCE.md).
The `fake6` profile exercises the same bridge with six axes, different joint
names, opposite shoulder direction, a zero offset and a normalized gripper.

Both profiles use in-memory followers. No command opens CAN, enables torque,
loads a hardware SDK or connects a camera. The scene image is an uncalibrated
top/side diagram. There is no object physics, contact sensing, depth, 3D
localization, actor binding or automatic task grader. A closed gripper proves
only the simulated opening. A completed run reports `task_success=None`.

## Try the SDK without a model

Run from the repository root with Python 3.11+ and a virtual environment.

```sh
python -m pip install -e '.[lerobot]'
python examples/lerobot/demo.py readonly
python examples/lerobot/demo.py openarm
python examples/lerobot/demo.py fake6
```

The [demo](../examples/lerobot/demo.py) starts a private loopback environment
and uses the public SDK over HTTP. It captures a scene and, for the two motion
stations, moves the measured grasp site 15 mm along world X, closes and opens
the gripper, then holds. It saves the SDK run under `runs/`. The extra installs
the numerical and collision libraries used by the simulator. The upstream
LeRobot distribution is optional for offline interface checks.

## Prepare an environment for a planner

Start a fresh service per episode. The output directory must be new.

```sh
python -m uni_robot_agent.integrations.lerobot.server \
  --config examples/lerobot/openarm.yaml --output-dir runs/arm-env-01 \
  --instruction "Inspect the arm and describe the measured grasp site."
```

In a separate terminal, use your [planner configuration](running.md) and
connect to the service. To validate the CLI offline first, append
`--validate-config`.

```sh
uni-robot-agent run --integration lerobot --robot-id openarm_01 \
  --env-url http://127.0.0.1:18760 --model YOUR_MODEL \
  --no-sam3 --tool-profile direct
```

| Station | Expected ID | Tool profiles |
|---|---|---|
| [OpenArm](../examples/lerobot/openarm.yaml) | `openarm_01` | `direct`, `clean`, `readonly` |
| [Six-axis](../examples/lerobot/fake6.yaml) | `fake6_01` | `direct`, `clean`, `readonly` |
| [Observation only](../examples/lerobot/readonly.yaml) | `openarm_01` | `readonly` |
| [OpenArm remote host](../examples/lerobot/openarm_remote.yaml) | `openarm_01` | `direct`, `clean`, `readonly` |
| [Six-axis remote host](../examples/lerobot/fake6_remote.yaml) | `fake6_01` | `direct`, `clean`, `readonly` |
| [Observation-only remote host](../examples/lerobot/readonly_remote.yaml) | `openarm_01` | `readonly` |

A session checks the ID and simulation flags before assembling tools.
Selecting `readonly` hides motion in that session. To reject motion from
every client, set station `mode: readonly` (the default). Only `simulate`
enables motion. The YAML defaults to `backend: local` (in-memory follower).
Setting `backend: remote` selects an explicit loopback HTTP `RobotHost` via
`device_url` (`http://127.0.0.1:PORT`) and optional `lease_ttl_ms` (100 to
30000 ms, default 15000). The YAML also accepts `max_steps` (default 3000
simulated ticks), `base_pose` (world XYZ metres and fixed-axis XYZ radians) and
`obstacles` (axis-aligned world boxes with `center_m` and full `size_m` lists).
Unknown keys, non-loopback `device_url` values and hardware modes are rejected.

## Connect the environment service to a loopback RobotHost

The controller-side RUA environment service can talk to a standalone `lerobot_robot_remote` `RobotHost` over
IPv4 loopback HTTP (`127.0.0.1`). Keep `lerobot_robot_remote` installed in the
environment service's Python 3.12 virtual environment. For sibling checkouts,
run `python -m pip install -e ../lerobot_robot_remote` from the RUA repository.
The planner still connects to the RUA environment URL
(`http://127.0.0.1:18760`). Reserve the RobotHost port for `--device-url`.

For each run, start one host and use the matching demo in a second terminal.
Stop the host before switching profiles on the same port.

### 1. Start a simulated RobotHost

```sh
# OpenArm simulation (writable)
python -m lerobot_robot_remote.host.server \
  --robot-id openarm_01 --profile openarm --simulate --port 18770

# Fake6 simulation (writable)
python -m lerobot_robot_remote.host.server \
  --robot-id fake6_01 --profile fake6 --simulate --port 18770

# Read-only observation host (omit --simulate)
python -m lerobot_robot_remote.host.server \
  --robot-id openarm_01 --profile openarm --port 18770
```

### 2. Run the demo or RUA environment service

```sh
# Model-free SDK demo against a running loopback RobotHost
python examples/lerobot/demo.py openarm --device-url http://127.0.0.1:18770
python examples/lerobot/demo.py fake6 --device-url http://127.0.0.1:18770
python examples/lerobot/demo.py readonly --device-url http://127.0.0.1:18770

# Or start the RUA environment service for a planner
python -m uni_robot_agent.integrations.lerobot.server \
  --config examples/lerobot/openarm_remote.yaml --output-dir runs/remote-host-01
```

Pass `--device-url http://127.0.0.1:PORT` to `uni_robot_agent.integrations.lerobot.server`
to override the `device_url` in a `backend: remote` YAML file.

With `backend: remote`, RUA keeps FK, IK, collision checking and whole-path
planning locally, validates the host's `robot_id`, `boot_id`, `mode == "simulate"`,
`profile`, `period_ms`, feature names/units and capabilities, encodes each
planned path with `FeatureMapper.encode`, and submits the complete trajectory
once with `expected_revision` and a unique `command_id` bound to the RUA
request identity. In `mode: simulate`, the adapter acquires an exclusive control
lease, renews it while the episode stays open, stops any active command and
releases the lease on finish or close, requires `stop_confirmed` from completed
or interrupted receipts, and never replays a trajectory after a lost reply. In
`mode: readonly`, it only reads observations and acquires no lease. Physical
hardware remains rejected.

The environment service appends the request ID, device command ID, host boot
ID and expected revision to `device_commands.jsonl` in its output directory
before submission. A journal entry records intent only. Query the matching
boot's command receipt for execution evidence. The SDK demo uses a temporary
environment directory. Use the environment server for a persistent journal.

## Connect RUA to a remote station over SSH

Run the simulator on the station computer. Run the probe, SDK or planner on
the controller. Install the project with the `lerobot` extra for the simulator
and example, and activate each machine's virtual environment. The controller
needs OpenSSH with Unix socket forwarding, a verified host key, noninteractive
authentication and permission to forward to the remote loopback port. Use a
dedicated SSH config alias such as `arm-lab` without additional forwards.
Configure the SSH username, key and optional non-default SSH port there.

### Station computer

Prepare one episode. Pick an unused output directory for each launch.

```sh
python -m uni_robot_agent.integrations.lerobot.server \
  --config examples/lerobot/openarm.yaml --output-dir runs/remote-arm-01
```

The service stays on `127.0.0.1:18760`. Keep it running through receipt lookup.
Use `--port` for another station port and update the controller's `--env-url`.
The URL is interpreted on the station when `--ssh-host` is set.

### RUA controller

Inspect the station first. The probe only issues GET requests. It does not
capture a new frame, advance the sequence, claim control or finish the episode.
Omit `--images` to skip downloading the published RGB images.

```sh
python -m uni_robot_agent.integrations.lerobot.remote \
  --ssh-host arm-lab --robot-id openarm_01 --images runs/remote-check
```

Check the robot ID, profile, simulation flag, arm names, control frames and
state. `snapshot_version_matches` compares the last publication to the service's
reported state version. It cannot establish sensor freshness. For a new
simulation expect `lifecycle=active`, `next_sequence=1` and the `path` capability
for motion. Copy the returned `episode_id` into `RUN_ID` and choose **one** of
these clients per episode.

```sh
RUN_ID='replace-with-episode-id'

# Model-free simulation, including a 15 mm translation and gripper checks
python examples/lerobot/demo.py openarm --ssh-host arm-lab --run-id "$RUN_ID"

# Alternative for a fresh episode with a configured planner
uni-robot-agent run --integration lerobot --robot-id openarm_01 \
  --ssh-host arm-lab --env-url http://127.0.0.1:18760 --run-id "$RUN_ID" \
  --no-sam3 --tool-profile direct --model YOUR_MODEL \
  --instruction "Inspect the simulated arm and report its grasp-site position."
```

The SDK accepts the same settings in a [SessionConfig](sdk.md). This example
finishes its own simulated episode on exit, even in the readonly profile.

```python
from uni_robot_agent import Session, SessionConfig

config = SessionConfig(
    integration="lerobot",
    env_url="http://127.0.0.1:18760",
    integration_options={
        "robot_id": "openarm_01",
        "ssh_host": "arm-lab",
        "run_id": "replace-with-episode-id",
    },
    tool_profile="readonly",
    no_sam3=True,
)
with Session(config) as session:
    print(session.tools.call("capture_scene").extra)
```

Each SSH client owns a private temporary Unix socket and a forwarding process.
It checks the host key, connects to the specified remote loopback port and
closes the forward with the client. There is no automatic reconnect or direct
TCP fallback. Use a single controller per station. Sequencing rejects duplicate
and out-of-order writes but does not grant an exclusive operator lease.

### Lost response

If a write loses its response, the session looks up its receipt without
repeating the command. When unresolved, check `pending_request_id` and
`episode_identity.episode_id` in the controller's `result.json`. Use the
original IDs while the same service is still running.

```sh
python -m uni_robot_agent.integrations.lerobot.remote \
  --ssh-host arm-lab --robot-id openarm_01 --run-id "$RUN_ID" \
  --request-id "$REQUEST_ID"
```

A completed request can contain rejected or partial execution. Check
`result.execution_status`, feedback and measured state. Missing or running
receipts and unknown outcomes do not establish that motion stopped. Do not
replay the request. A restarted simulator has a new ID and no old receipts.

### Contract for the station developer

The peer must serve the RUA [environment routes](../uni_robot_agent/services/environment/routes.py).
A standalone LeRobot follower or policy server does not implement this API.
Reuse [EnvironmentService](../uni_robot_agent/services/environment/service.py)
and the [typed contracts](../uni_robot_agent/services/environment/contracts.py)
to keep request ordering, snapshots and receipt handling on the station.

| Route | Controller behavior |
|---|---|
| `GET /info` | Check protocol 4, tool schema 8, integration `lerobot`, episode ID and `environment.metadata.robot_id`. Require opposing boolean `simulation` and `physical_hardware` flags. |
| `GET /snapshots/latest`, `GET /artifacts/{id}` | Probe published state and optionally verify RGB artifacts by size and digest. |
| `GET /records?index=0` | Initialize the shared episode projection from the first record. |
| `POST /captures`, `POST /steps`, `POST /finish` | Submit typed requests with episode ID, request ID and sequence. A step includes `expected_state_version` and one whole `PathCommand`. |
| `GET /requests/{id}` | Inspect the original request identity, status and result after a lost acknowledgement. |

After discovery, the client sends `X-Episode-ID` on subsequent requests.
The wire pose uses world metres and a WXYZ quaternion. Joints use radians
and opening is normalized from 0 closed to 1 open. Keep device units, CAN,
trajectory timing and local stopping on the station. Only the GET probe can
inspect a compatible peer declaring physical hardware. All LeRobot tool
sessions reject it. Hardware operation still requires a commissioned local
controller, fresh measurements, exclusive ownership and independent stopping.

## Extend the simulator

1. Register the profile name in `Station.profile` in
   [config.py](../uni_robot_agent/integrations/lerobot/config.py). Add a matching
   packaged URDF and profile YAML. Pin the URDF digest and retain asset licenses.
   The loader supports a parent-first, fixed-base serial chain of bounded
   revolute joints with a fixed TCP and optional paired fingers.
2. Map every scalar position action by name, joint unit, direction and offset.
   Specify the gripper endpoints, initial angles, TCP and diagnostic view name.
   [LeRobotBridge](../uni_robot_agent/integrations/lerobot/bridge.py) checks
   the LeRobot `action_features` and `observation_features` dictionaries and
   keeps requested, applied and measured values separate. Additional observation
   fields are permitted. Extra action channels require a deliberate extension.
3. Verify the measured home pose, independent FK references, IK, calibration
   round trips, rejected paths, tracking faults and end-to-end SDK calls. Use
   a test double for device I/O when checking an upstream follower implementation.

The shared tools emit one `PathCommand`. The simulator interpolates Cartesian
waypoints, solves bounded damped least squares from the preceding joints,
then time-scales a shape-preserving cubic joint path. The 50 Hz clock advances
in simulated ticks. Joint rates are bounded by the lower of 1 rad/s and the URDF
limit, with a 5 rad/s² simulation acceleration bound. A joint hold must match
the measured angles. Every sample is checked before the first write. A planning
refusal consumes no ticks. Lost acknowledgements block motion for the rest of
the episode and invalidate its result.

FCL checks nonadjacent link meshes at discrete samples, allowing opposing finger
contact. Link convex hulls are used against station boxes. Sampling can miss
collisions between ticks, and convex hulls can reject otherwise valid paths.
The solver can reject reachable goals when the seed or joint limits prevent
local convergence. These checks do not establish physical safety or real-time
performance. A physical integration would need independent device ownership,
feedback freshness, stopping, calibration and commissioning.
