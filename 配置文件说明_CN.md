# openarmx_teleop_ker 配置文件说明

[English configuration reference](CONFIGURATION.md)

本包通过 YAML 配置把 KER 外骨骼数据转换成机器人控制器命令。适配新机器人时，通常只需要复制一个 YAML 文件，修改机器人关节名、外骨骼索引、控制器话题和每个关节的映射范围，不需要修改 Python 源码。

## 1. 启动方式

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py robot:=openarmx
ros2 launch openarmx_teleop_ker teleop_ker.launch.py robot:=openarm_2.0
ros2 launch openarmx_teleop_ker teleop_ker.launch.py config_file:=/绝对路径/my_robot.yaml
```

`robot` 对应 `config/<robot>.yaml`；`config_file` 优先级更高。修改 YAML 后需要重新构建并 source 安装空间。

## 2. 顶层字段

```yaml
schema_version: 2
robot_info: {name: OpenArmX, model: v10}
source:
  type: ker
  packet_field: angles
  unit: degree
  expected_length: 16
```

| 字段 | 含义 | 可选值/说明 |
|---|---|---|
| `schema_version` | 配置协议版本 | 当前必须为整数 `2` |
| `robot_info` | 机器人说明信息 | `name`、`model`、`description` 为说明字段 |
| `source.type` | 数据来源 | 当前为 `ker` |
| `source.packet_field` | 数据包中的数组字段 | KER 默认是 `angles` |
| `source.unit` | 原始数组单位 | `degree`、`rad`、`normalized` 或 `custom` |
| `source.expected_length` | 期望最小数据长度 | 整数；不需要检查时可省略 |

## 3. `transform_defaults`

```yaml
transform_defaults:
  input_unit: degree
  output_unit: rad
  scale: 1.0
  offset: 0.0
  clamp_input: true
  clamp_output: true
```

这些是每个关节 `transform` 的默认值。某个关节单独写的字段会覆盖默认值。

| 字段 | 含义 |
|---|---|
| `input_unit` | `input_range` 使用的单位，通常为 `degree` 或 `rad` |
| `output_unit` | `output_range`、`offset` 和最终命令的单位，例如 `rad` 或 `m` |
| `scale` | 范围映射后乘以该系数；默认 `1.0` |
| `offset` | 乘法后加上的偏置；默认 `0.0` |
| `clamp_input` | 是否先把输入限制在 `input_range` 内 |
| `clamp_output` | 是否启用最终 `min`/`max` 限制 |

当前源码会实际转换 `degree` 与 `rad`；其它单位由配置中的数值直接表达，必须保证范围单位一致。

## 4. `source_channels`

```yaml
source_channels:
  left_joint1: 0
  left_trigger: 7
```

键是可读的通道名，值是 KER 数组索引，从 `0` 开始。每个输出关节通过 `source` 引用通道名。索引不能为负数，不能引用不存在的通道。

## 5. `startup`

```yaml
startup:
  ramp_sec: 3.0
  positions:
    robot_joint1: 0.0
```

节点第一次收到目标，或传输异常后恢复时，会从当前 `/joint_states` 位置平滑插值到目标。

| 字段 | 含义 |
|---|---|
| `ramp_sec` | 缓启动时间，单位秒；`0` 表示关闭插值 |
| `positions` | 没有收到 `/joint_states` 时的备用起始位置，单位必须与对应输出一致 |

## 6. `filter`

```yaml
filter:
  enabled: true
  type: jump_reject
  max_delta: 20.0
  confirm_samples: 2
  confirmation_delta: 5.0
```

| 字段 | 含义 |
|---|---|
| `enabled` | 是否启用滤波 |
| `type` | `jump_reject`（推荐）或 `hampel` |
| `max_delta` | `jump_reject` 的单帧跳变阈值，单位是 `source.unit`；可为一个数，或每个输入通道一个数的数组 |
| `confirm_samples` | `jump_reject` 确认新位置所需连续采样数；推荐 `2`，表示最多暂存一个输入包 |
| `confirmation_delta` | 确认阶段相邻新值的最大差，单位同 `max_delta`；可为数值或通道数组。缺省时等于 `max_delta` |
| `window_size` | 仅 `hampel` 使用：历史样本数量，通常为 `5`～`9` |
| `n_sigmas` | 仅 `hampel` 使用：离群判断倍数，常用 `3.0` |
| `min_threshold` | 仅 `hampel` 使用：最小离群阈值，单位是 source 原始单位 |

遥操推荐 `jump_reject`：它不会平滑或修改正常小幅连续动作；只有单帧超过 `max_delta` 的值才会暂时保持上一帧，并在后续数据落在同一新位置附近时接受。它适用于偶发编码器尖峰。

`hampel` 会用历史中位数替换它认为异常的采样。虽然能消除尖峰，但快速、正常的遥操运动也可能被误判，因此不建议在常规遥操中启用。

注意：输入滤波不能绝对地区分“持续错误值”和“真实快速动作”。防止机器人机械臂突然移动的最终防线应是下面的 `safety.max_step`；它在输出侧限速，不会丢弃或篡改外骨骼的目标角度。

## 7. `safety`

```yaml
safety:
  reject_nan: true
  reject_infinite: true
  hold_last_valid: true
  max_step:
    enabled: true
    values:
      left_arm: [0.05, 0.05]
```

| 字段 | 含义 |
|---|---|
| `reject_nan` | 丢弃含 NaN 的转换结果 |
| `reject_infinite` | 丢弃含正/负无穷的转换结果 |
| `hold_last_valid` | 无效数据到来时继续使用上一帧有效命令 |
| `max_step.enabled` | 是否限制每次发布的最大变化量 |
| `max_step.values` | 按 output 名称配置数组；长度必须等于该 output 的关节数，单位是输出单位 |

例如 `left_arm: [0.05, 0.05]` 表示左臂两个关节每个发布周期最多变化 `0.05`（通常是弧度）。

## 8. `outputs`

每个 output 对应一个 ROS 控制器。`joints` 列表顺序必须与控制器期望的命令顺序完全一致。

支持三种 `type`：

| type | endpoint 字段 | ROS 接口 |
|---|---|---|
| `forward_position` | `topic` | `std_msgs/msg/Float64MultiArray` |
| `joint_trajectory` | `topic` | `trajectory_msgs/msg/JointTrajectory` |
| `gripper_action` | `action` | `control_msgs/action/GripperCommand` |

示例：

```yaml
outputs:
  - name: left_arm
    type: forward_position
    topic: /left_forward_position_controller/commands
    joints:
      - name: robot_left_joint1
        source: left_joint1
        transform:
          input_unit: degree
          output_unit: rad
          input_range: [-90, 90]
          output_range: [-1.57, 1.57]
          scale: 1.0
          offset: 0.0
          clamp_input: true
          clamp_output: true
          min: -1.57
          max: 1.57
```

### 8.1 关节 transform

处理顺序为：

```text
原始值 → 单位转换 → clamp_input → input_range 到 output_range 映射
      → scale → offset → clamp_output 的 min/max 限制 → 发布
```

`input_range` 和 `output_range` 都是两个数，可以反向书写。反向运动不需要额外的 `invert` 参数：

```yaml
input_range: [0, 60]
output_range: [0.044, 0.0]
```

表示 `0` 对应 `0.044`、`60` 对应 `0.0`。

`min` 和 `max` 是可选的最终安全边界；只有 `clamp_output: true` 时才会执行。

### 8.2 夹爪示例

OpenArmX 线性夹爪：

```yaml
transform:
  input_unit: degree
  output_unit: m
  input_range: [0, 60]
  output_range: [0.044, 0.0]
  min: 0.0
  max: 0.044
```

OpenArm 2.0 的独立 action 夹爪：

```yaml
- name: left_gripper
  type: gripper_action
  action: /left_gripper_controller/gripper_cmd
  joints:
    - name: openarm_left_finger_joint1
      source: left_trigger
      transform: {input_unit: degree, output_unit: m, input_range: [0, 60], output_range: [0.044, 0.0]}
```

## 9. 添加新机器人步骤

1. 复制 `config/demo.yaml`。
2. 修改 `robot_info`。
3. 按真实 KER 数据顺序填写 `source_channels`。
4. 为每个 controller 创建一个 output。
5. 按 controller 顺序填写 `joints`。
6. 为每个关节设置正确的输入/输出范围和单位。
7. 需要反向时交换 `output_range` 两端。
8. 设置夹爪的 `m` 输出范围或 action 接口。
9. 设置缓启动、滤波和安全参数。
10. 用 `ros2 topic echo` 或 action 工具确认命令数值和方向。

## 10. 常见错误

- `configuration requires schema_version: 2`：配置不是新协议格式。
- `unknown source channel`：关节中的 `source` 未在 `source_channels` 定义。
- 控制器报 update error：通常是 `joints` 数量或顺序与控制器不一致。
- 夹爪只到边界：检查 `output_unit`、`output_range`、`min/max` 和左右 trigger 索引。
- 启动瞬间跳动：增大 `startup.ramp_sec`，并确认 `/joint_states` 正常发布。
