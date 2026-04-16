# Dex Hand Utils

Utility nodes for DexHand gripper action adapter with configurable joint mapping.

## hand_gripper_action_adapter

Provides a `control_msgs/action/ParallelGripperCommand` action server interface that converts gripper commands to position commands for the 6-joint dexterous hand. This allows standard gripper action clients to work with the dexterous hand using configurable YAML-based joint mapping.

### Features
- Action server compatible with standard gripper action clients
- Topic subscriber for simple gripper commands (no action feedback)
- Converts parallel gripper commands to 6-joint hand positions using YAML configuration
- Linear interpolation between configured mapping points for smooth motion
- Configurable execution duration for different hand speeds
- YAML-based mapping allows customization of grip patterns
- Automatic max_gripper_width determination from configuration

### Joint Mapping

The adapter maps gripper width commands to the following 6 joints:
1. `thumb_proximal_yaw_joint` - Thumb yaw movement
2. `thumb_proximal_pitch_joint` - Thumb pitch/flex movement
3. `index_proximal_joint` - Index finger flex
4. `middle_proximal_joint` - Middle finger flex
5. `ring_proximal_joint` - Ring finger flex
6. `pinky_proximal_joint` - Pinky finger flex

### Parameters
- `action_server_name` (string, default: `hand_gripper_cmd`) - Name of the action server
- `gripper_command_topic` (string, default: `hand_gripper_command`) - Topic for simple gripper commands
- `position_controller_topic` (string, default: `/dexhand_position_controller/commands`) - Topic for position controller commands
- `mapping_config_file` (string, default: `gripper_joint_mapping_3finger.yaml`) - YAML mapping configuration file
- `execution_duration` (double, default: `2.0`) - Duration for hand action execution (seconds)

### Topics
- `~/hand_gripper_cmd` (control_msgs/action/ParallelGripperCommand) - Action server for gripper commands
- `~/hand_gripper_command` (control_msgs/msg/GripperCommand) - Subscriber for simple gripper commands
- Position controller topic (std_msgs/Float64MultiArray) - Position commands to hand controller

### Configuration Files

Generic (legacy):
- `config/gripper_joint_mapping_3finger.yaml` - 3-finger gripper mimicking (max_width: 0.055m)
- `config/gripper_joint_mapping_2finger.yaml` - 2-finger parallel gripper mimicking (max_width: 0.060m)

RH56E2-specific:
- `config/rh56e2_gripper_joint_mapping_2finger.yaml` - 2-finger parallel gripper (max_width: 0.060m)
- `config/rh56e2_gripper_joint_mapping_3finger.yaml` - 3-finger tripod gripper (max_width: 0.060m)
- `config/rh56e2_gripper_joint_mapping_5finger.yaml` - 5-finger power grasp (max_width: 0.080m)

RH56-specific:
- `config/rh56_gripper_joint_mapping_2finger.yaml` - 2-finger parallel gripper (max_width: 0.060m)
- `config/rh56_gripper_joint_mapping_3finger.yaml` - 3-finger tripod gripper (max_width: 0.060m)
- `config/rh56_gripper_joint_mapping_5finger.yaml` - 5-finger power grasp (max_width: 0.080m)

The YAML mapping format:
```yaml
gripper_joint_mapping:
  # 3-finger configuration example
  - gripper_width: 0.000  # meters
    joint_positions: [0.0, 0.6, 1.47, 1.47, 1.2, 1.3]  # radians
  - gripper_width: 0.055  # max_width determined from last entry
    joint_positions: [1.1, 0.0, 0.0, 0.0, 0.9, 1.0]  # thumb, index, middle open; ring/pinky neutral

  # 2-finger configuration example
  - gripper_width: 0.000  # meters
    joint_positions: [0.0, 0.6, 1.47, 1.0, 1.0, 1.0]  # radians
  - gripper_width: 0.060  # max_width for 2-finger
    joint_positions: [1.2, 0.0, 0.0, 0.7, 0.7, 0.7]  # thumb, index open; others neutral
```

## Usage

### Hand Gripper Action Adapter

```bash
# Run the hand gripper action adapter with default parameters
ros2 run dexhand_utils hand_gripper_action_adapter

# Run with custom parameters
ros2 run dexhand_utils hand_gripper_action_adapter --ros-args \
  -p action_server_name:=my_hand_gripper_cmd \
  -p gripper_command_topic:=my_hand_gripper_command \
  -p execution_duration:=3.0

# Run with 2-finger gripper mapping
ros2 run dexhand_utils hand_gripper_action_adapter --ros-args \
  -p mapping_config_file:=gripper_joint_mapping_2finger.yaml

# Send gripper commands via action (with feedback)
ros2 action send_goal /hand_gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {position: [0.03], max_effort: [10.0]}}"

# Send simple gripper commands via topic (no feedback)
ros2 topic pub /hand_gripper_command control_msgs/msg/GripperCommand "{position: 0.03, max_effort: 10.0}"

# Close hand via topic
ros2 topic pub /hand_gripper_command control_msgs/msg/GripperCommand "{position: 0.0, max_effort: 5.0}"
```