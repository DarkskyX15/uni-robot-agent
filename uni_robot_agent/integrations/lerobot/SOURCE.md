# Offline robot models

The right OpenArm 2.0 arm, pinch gripper and ten unmodified collision STL
meshes come from [Enactic openarm_description](https://github.com/enactic/openarm_description/tree/1717c4fa8948cb8156fb1eea48307f5634a269e2).
Copyright 2025–2026 Enactic, Inc. Distributed under the
[Apache License 2.0](models/OPENARM_LICENSE.txt). The upstream revision is
`1717c4fa8948cb8156fb1eea48307f5634a269e2`.

Generate the URDF in a ROS environment with that package on the search path.

```sh
xacro urdf/openarm.urdf.xacro robot_preset:=v2/right_arm_with_pinch_gripper \
  emit_grasp_frame:=true ros2_control:=false > openarm.urdf
```

The packaged URDF drops visual elements, flattens the referenced collision
mesh paths to `package://meshes/<basename>`, and retains the upstream joint
origins, axes, limits, inertials, finger mimic and grasp frame. The profile
pins the resulting URDF digest. Its home pose and opening mapping are
simulation fixtures. They are not measurements of an installed arm.

`fake6.urdf` is a synthetic six-axis test model created for this integration.
Neither model requires ROS or external assets at run time.
