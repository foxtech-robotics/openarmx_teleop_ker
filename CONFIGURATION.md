# Configuration schema v2 (English)

[中文配置说明 / Chinese](配置文件说明_CN.md)

This package converts KER exoskeleton packets into robot controller commands using YAML. To support another robot, copy `config/demo.yaml` and change the YAML; Python code should not need modification.

## Launch

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py robot:=openarmx
ros2 launch openarmx_teleop_ker teleop_ker.launch.py robot:=openarm_2.0
ros2 launch openarmx_teleop_ker teleop_ker.launch.py config_file:=/absolute/path/my_robot.yaml
```

`config_file` has precedence over `robot`; `robot` names a file under `config/`.

## Top-level fields

```yaml
schema_version: 2
robot_info: {name: OpenArmX, model: v10, description: optional text}
source:
  type: ker                    # Currently: ker
  packet_field: angles         # KER array field
  unit: degree                 # degree, rad, normalized, or custom
  expected_length: 16          # Optional minimum array length
```

`schema_version` must be integer `2`. `source_channels` maps readable names to zero-based packet indices. Every joint `source` must reference one of those names.

## Transform defaults and joint mapping

```yaml
transform_defaults:
  input_unit: degree           # Unit used by input_range
  output_unit: rad             # Unit sent to the controller (rad, degree, m, custom)
  scale: 1.0
  offset: 0.0
  clamp_input: true
  clamp_output: true
```

These defaults are merged into every joint transform; a per-joint value overrides them. The processing order is:

```text
raw value -> unit conversion -> clamp_input -> input_range/output_range mapping
           -> scale -> offset -> optional output min/max -> publish
```

The implementation converts `degree` and `rad`; other units are numeric labels and their ranges must already use consistent units. `clamp_input: false` allows extrapolation outside `input_range`; `clamp_output` controls the final `min`/`max` safety limits.

Reverse a joint by reversing `output_range`; no `invert` field is used:

```yaml
input_range: [0, 60]
output_range: [0.044, 0.0]
```

`min` and `max` are optional final limits and are applied only when `clamp_output` is true.

## Startup and safety

```yaml
startup:
  ramp_sec: 3.0
  positions: {joint_name: 0.0}    # Fallback when /joint_states is unavailable
safety:
  reject_nan: true
  reject_infinite: true
  hold_last_valid: true
  max_step:
    enabled: true
    values: {left_arm: [0.05, 0.05]}
```

`ramp_sec` interpolates from current `/joint_states` to the first target (and after transport recovery). `max_step.values` contains one output-unit limit per joint and is applied every publish cycle.

## Filtering

```yaml
filter:
  enabled: true
  type: jump_reject              # Recommended; hampel is legacy
  max_delta: 20.0                # Source-unit one-sample jump threshold
  confirm_samples: 2
  confirmation_delta: 5.0
```

`jump_reject` holds an isolated large jump for confirmation but passes normal motion unchanged. `max_delta` and `confirmation_delta` may be scalars or arrays matching the source length. `hampel` additionally accepts `window_size`, `n_sigmas`, and `min_threshold`, but can mistake fast intentional movements for outliers and is not recommended for normal teleoperation.

## Outputs and controller types

```yaml
outputs:
  - name: left_arm
    type: forward_position       # forward_position, joint_trajectory, gripper_action
    topic: /left_forward_position_controller/commands
    joints:
      - name: robot_left_joint1   # Exact controller order
        source: left_joint1
        transform:
          input_range: [-90, 90]
          output_range: [-1.57, 1.57]
          input_unit: degree
          output_unit: rad
          scale: 1.0
          offset: 0.0
          clamp_input: true
          clamp_output: true
          min: -1.57
          max: 1.57
```

`forward_position` publishes `std_msgs/msg/Float64MultiArray`; `joint_trajectory` publishes `trajectory_msgs/msg/JointTrajectory`; `gripper_action` sends `control_msgs/action/GripperCommand` using the first listed joint and an `action` endpoint instead of `topic`. Linear grippers should explicitly use `output_unit: m` and metre ranges.

## Adding a robot

1. Copy `config/demo.yaml` and set `robot_info`.
2. Fill `source_channels` in the actual KER packet order.
3. Add one output per controller; match joint count and order exactly.
4. Set units and ranges for each joint; reverse `output_range` for opposite direction.
5. Configure gripper topic/action and metre limits.
6. Tune startup, filter, `max_step`, and final limits.
7. Rebuild with `colcon build --packages-select openarmx_teleop_ker --symlink-install`, source the workspace, and validate with fake hardware first.

## Common errors

- `configuration requires schema_version: 2`: old or malformed schema.
- `unknown source channel`: a joint references an undefined channel.
- Controller update error: endpoint, type, joint count, or order does not match the controller.
- Gripper reaches only an end stop: check trigger index, units, ranges, and `min`/`max`.
