# LeRobot simulation milestones M1 and M2

## Purpose and main changes

Exercise the LeRobot position interface through the shared robot tools without
a physical device. OpenArm 2.0 and a synthetic six-axis model use one bridge,
planner and prepared-episode lifecycle. Simulated positions and collision tests
do not constitute hardware commissioning.

## Files changed

| Repository path | Change |
|---|---|
| `uni_robot_agent/integrations/lerobot/__init__.py` | Integration registration, profiles, identity and outcome checks |
| `uni_robot_agent/integrations/lerobot/prompt.py` | Simulation context |
| `uni_robot_agent/integrations/lerobot/config.py` | Validate station and profile settings |
| `uni_robot_agent/integrations/lerobot/bridge.py` | Map LeRobot features and implement simulated I/O |
| `uni_robot_agent/integrations/lerobot/adapter.py` | State, diagnostic images, preflight, execution and receipts |
| `uni_robot_agent/integrations/lerobot/server.py` | Serve a prepared episode over loopback |
| `uni_robot_agent/integrations/lerobot/kinematics.py` | URDF tree, TCP transforms and bounded IK |
| `uni_robot_agent/integrations/lerobot/motion.py` | Waypoints and time parameterization |
| `uni_robot_agent/integrations/lerobot/collision.py` | Mesh and station collision tests |
| `uni_robot_agent/integrations/lerobot/SOURCE.md` | Upstream revision and modifications |
| `pyproject.toml` | Simulation dependencies and package data |
| `MANIFEST.in` | Include assets and example stations in source distribution |
| `scripts/release/runtime_source.py` | Carry the simulation extra into the native distribution |
| `scripts/validation/release_contents.py` | Verify packaged collision meshes |
| `docs/integrations.md` | Register the integration |
| `docs/lerobot.md` | Usage, extension guide and limitations |
| `CHANGELOG.md` | Announce the new integration |
| `notes/README.md` | English notes index and integration area |
| `notes/README.zh-CN.md` | Preserve the Chinese guide and register the same area |
| `notes/specs/integrations/lerobot.md` | Record the integration contract |
| `notes/changes/integrations/2026-12-29-lerobot-simulation.md` | Record this change |
| `tests/test_lerobot.py` | Local-only CPU and HTTP regression tests |
| `tests/test_lerobot_upstream.py` | Local-only upstream follower test with a mock bus |
| `examples/lerobot/demo.py` | SDK demonstration or station configuration |
| `examples/lerobot/fake6.yaml` | SDK demonstration or station configuration |
| `examples/lerobot/openarm.yaml` | SDK demonstration or station configuration |
| `examples/lerobot/readonly.yaml` | SDK demonstration or station configuration |
| `uni_robot_agent/integrations/lerobot/profiles/fake6.yaml` | Robot layout and feature mapping |
| `uni_robot_agent/integrations/lerobot/profiles/openarm.yaml` | Robot layout and feature mapping |
| `uni_robot_agent/integrations/lerobot/models/OPENARM_LICENSE.txt` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/fake6.urdf` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/base_link.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/ee_base_link.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/finger_inner.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/finger_outer.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link1.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link2.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link3.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link4.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link5.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/meshes/link6.stl` | Simulation model, collision asset or license |
| `uni_robot_agent/integrations/lerobot/models/openarm.urdf` | Simulation model, collision asset or license |
