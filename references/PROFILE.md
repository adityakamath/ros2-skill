# Profile JSON Field Reference

Load this file when you need to look up a specific profile field name, understand the full JSON shape, or check robot-type detection rules.

## JSON Shape

```
{
  "summary": {                          ← always load; compact
    ← Fields with no detected value are ABSENT (never null/[]/{}). Missing key = not detected.
    "robot_type": "mobile_base",        ← primary type (see types below)
    "robot_features": ["pantilt"],      ← supplementary features alongside primary type
    "robot_type_evidence": {            ← signals that drove the detected type
      "mobile_base": ["topic:/cmd_vel", "ament:nav2"],
      "pantilt": ["pkg:my_pantilt_driver"]
    },
    "packages": ["my_bringup", "my_nav"],
    "launch_files": ["bringup.launch.py", "nav2_bringup.launch.py"],  ← filenames from workspace; keys into detail
    "urdf_files": ["/path/to/robot.urdf.xacro"],  ← primary packages only; deduplicated
    "velocity_topics": [{"topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist"}],  ← topic+type objects
    "safety_limits": {
      "sources": [                        ← one entry per YAML config that had a velocity limit
        {"file": "teleop_joy.yaml", "path": "...", "linear_x": 0.5, "linear_y": 0.3, "angular_z": 1.0},
        {"file": "nav2_params.yaml", "path": "...", "linear_x": 0.3, "angular_z": 0.8}
        ← axes with no limit are absent from each source entry
      ],
      "binding": {                        ← most restrictive per axis across all sources + URDF
        "linear_x": 0.3, "angular_z": 0.8
        ← linear_y only present for holonomic robots
      }
    },
    "has_lidar": true, "has_camera": true, "has_imu": true, "has_nav2": false,
    "sensor_mounts": [          ← sensor/actuator links from URDF; unresolved xacro variables excluded
      {                         ← sensor_type: camera|depth_camera|lidar|imu|sonar|gps|gripper
        "joint": "camera_joint", "link": "camera_link",
        "sensor_type": "camera",
        "xyz": [0.1, 0.0, 0.5],        ← position relative to parent link
        "rpy": [3.14159, 0.0, 0.0],    ← orientation; roll ≈ π → upside-down
        "image_rotation_deg": 180       ← visual sensors only; capture-image applies this
      }
    ],
    ← Drive / kinematics (present when ros2_control YAML was found)
    "drive_type": "differential",        ← differential|holonomic_omni|mecanum|ackermann|bicycle|tricycle
    "kinematics": {"wheel_radius": 0.05, "wheel_separation": 0.2},
    "controller_update_rate_hz": 100,
    "cmd_vel_topic": "/base_controller/cmd_vel",
    "odom_frame_ids": {"odom_frame_id": "odom", "base_frame_id": "base_link"},
    "active_controllers": ["base_controller", "joint_state_broadcaster"],
    "controller_plugins": ["diff_drive_controller/DiffDriveController", "joint_state_broadcaster/JointStateBroadcaster"],
    ← Hardware
    "hardware_interfaces": [{"name": "...", "plugin": "...", "joints": [...], "command_interfaces": [...], "state_interfaces": [...], "hardware_params": {...}}],
    "mock_hardware_available": false,    ← true when enable_mock_mode=true or a "mock"/"fake" launch arg exists
    "imu_config": {"plugin": "...", "state_interfaces": [...], "hardware_params": {...}, "broadcaster": {"frame_id": "imu_link", "publish_rate": 100}},
    ← Sensors
    "lidar_config": {"topic": "/scan", "frame_id": "lidar_link"},
    "obstacle_sensing": {                 ← what the obstacle stop watches (RULES-MOTION.md Rule 25)
      "version": 1, "base_frame": "base_footprint", "footprint_radius_m": 0.17,
      "sources": [{"type": "scan", "topic": "/scan"}, {"type": "pointcloud", "topic": "/tof/pointcloud"},
                  {"type": "depth", "topic": "/camera/depth/image_raw", "info_topic": "/camera/depth/camera_info"}],
      "collision_monitor": {"cmd_vel_in": "/cmd_vel_presafety", "cmd_vel_out": "/base_controller/cmd_vel",
                            "state_topic": "/collision_monitor_state", "polygons": ["FootprintApproach"]},
      "live_verified": false,             ← true once the topics were seen published on a running stack
      "incomplete": true                  ← only present on a section built quickly by a motion command (no workspace read); the next `profile context` replaces it with a scan
    },
    "camera_configs": [...],
    "sensor_filter_pipeline": [{"name": "range_filter", "type": "laser_filters/LaserScanRangeFilter", "source_file": "...", "params": {...}}],
    ← Navigation
    "localization_config": {"method": "ekf", "frequency_hz": 50, "fused_sources": {"odom0": "/base_controller/odom"}},
    "nav2_config": {"planner_plugins": [...], "controller_plugins": [...], "behavior_plugins": [...], "xy_goal_tolerance": 0.1, "yaw_goal_tolerance": 0.15},
    "maps": [{"name": "map", "type": "occupancy", "resolution": 0.05, "image": "map.pgm", "file": "map.yaml", "path": "..."}],
    ← Teleop / e-stop
    "teleop_config": {"cmd_vel_topic": "/cmd_vel", "joy_topic": "/joy", "scales": {"scale_linear_x": 0.5, "scale_angular_z": 1.0}},
    "estop_config": {"service_name": "/emergency_stop", "service_type": "std_srvs/srv/SetBool", "toggle_service": "/emergency_stop_toggle"},
    "velocity_chain": {"teleop_input": "/cmd_vel_teleop", "nav2_input": "/cmd_vel_smoothed", "output": "/cmd_vel_presafety", "mode_service": "/twist_switch"},
    "robot_services": {"save_map": {"service": "/save_map", "type": "std_srvs/srv/SetBool", "request": {"data": true}}},  ← joystick-bound services
    "toggles": {"emergency_stop": "/emergency_stop", "twist_switch": "/twist_switch"},  ← SetBool state services (see `services state`)
    "hardware_fitted": {"lidar": true, "gemini2": true},  ← from hardware.yaml; absent when the robot has none
    "battery_config": {"min_operating_voltage_v": 10.8, "source": "battery.yaml"},  ← pack volts below which motion is refused while discharging; absent when no battery params file declares it (then only the percentage gates)
    "lidar_scan_topic": "/scan", "imu_topics": [{"topic": "/imu_sensor_broadcaster/imu", "msg_type": "sensor_msgs/msg/Imu"}],
    ← TF / launch
    "tf_frames": {"urdf_links": ["base_link", "imu_link", ...], "map_frame": "map", "odom_frame": "odom", "base_frame": "base_link"},
    "launch_configurations": {"config": {"default": "base", "choices": ["base", "pantilt"], "description": "..."}},
    ← Package metadata
    "package_dependencies": {"my_robot_bringup": ["rclpy", "nav2_bringup", ...]}
  },
  "source_stamp": 1790000000.0,  ← newest workspace source file at scan time; `profile context` rescans when it moves
  "obstacle_overrides": {"footprint_radius_m": 0.18, "max_height_m": 0.4, "ignore_sources": ["/tof/pointcloud"],
                         "add_sources": [{"type": "scan", "topic": "/scan"}]},   (or "no_range_sensors": true)
                                  ← only from `profile set-obstacle`; kept across rescans
  "annotations": [              ← user-added free-text notes; ALWAYS read at session start
    {
      "added_at": "2026-05-12T...",
      "note": "Left motor encoder is worn — odometry drifts right."
    }
  ],
  "detail": {                           ← load on demand per launch file; null-stripped like summary
    "bringup.launch.py": {
      "path": "...", "package": "...",
      "launch_args": {
        ← unified: AST defaults + live-resolved values merged; no null values
        "config":       {"default": "base", "choices": ["base", "k2"], "description": "hw config"},
        "use_sim_time": {"default": "false"},
        "serial_port":  {"default": "/dev/ttySERVO", "description": "Serial port for motors"}
      },
      "includes": [                      ← sub-launch files included by this file
        {
          "source": "pkg:nav2_bringup/launch/bringup_launch.py",
          "package": "nav2_bringup", "file": "bringup_launch.py",
          "args_forwarded": {            ← "$ref" = pass-through; literal = hardcoded
            "use_sim_time": "$use_sim_time",
            "map_yaml_file": "$map_yaml"
          }
        }
      ],
      "yaml_files": [...], "urdf_files": [...], "joint_limits": {...}
    },
    ...
  }
}
```

## Loading the profile

`profile context` is the one call that gives an agent the robot: it creates a missing profile (from the workspace, else from the running graph), rescans when the sources changed, adds sections an older profile lacks, and prints a compact single-line JSON (velocity, limits, odometry, frames, sensors, `obstacle_stop`, services, launch files, annotations). SKILL.md runs it while the skill loads, so it is in context for the whole session; `profile show` is only for detail the compact form leaves out.

`obstacle_sensing` is read from the workspace (driver and Nav2 parameter files, launch remappings, collision-monitor and costmap settings, URDF) and completed from the running graph (scans, depth images, and clouds named like a driver's output such as `.../points` or `/tof/pointcloud`; add any other cloud with `--add-source`). Correct what cannot be read with `profile set-obstacle --radius M | --max-height M | --ignore-source TOPIC | --add-source scan|pointcloud|depth:TOPIC` (`--no-sensors` for a robot that has none, `--clear` removes the overrides). With no usable source, linear base motion is blocked. Sources that are not a sensor's own view (`/slam_toolbox/scan_visualization`, anything named visualization, costmap, map) are never used, even in a profile that lists them.

**Keeping the profile current.** `profile context` never makes the skill wait for a workspace scan (minutes on a large workspace): when the sources changed, obstacle sensing is new or was only built quickly, it answers at once from the existing profile (`profile_refreshing`) and rescans in the background, keeping the stored package filter (an empty filter stays empty); a missing profile is built in the background. `--wait` waits instead. One scan runs at a time (`.profiles/.scan.json`, `.profiles/.scan.lock`, output in `.profiles/scan.log`). A motion command never scans: an older profile gets the section from what it and the running graph hold, marked `incomplete`.

**Concurrent writers.** Profile files are written under `.profiles/.lock`. A scan takes what a person stored (annotations, `obstacle_overrides`, `camera_rotation_overrides`, `safety_overrides`) from the file as it is when the new profile is written, so a `profile set-obstacle` or `profile annotate` made during a scan is kept. `profile annotate`, `set-camera-rotation`, `set-safety-overlay`, `set-context` and `set-obstacle` edit the latest profile, and the daemon's live-source merge cannot overwrite them.

**Conditional controllers.** `conditional_controllers` maps a controller that is only spawned inside a launch `if` to that condition; do not expect it to be loaded.

**Odometry topic.** In `profile context`, `odom_topic` is the configured filtered (EKF) output and `odom_fallback_topic` the raw one; `plan`, `braking` and e-stop release use the filtered one only while it is published. The raw topic is the `odom<N>` fusion input, else `odom_frame_ids.odom_topic`; an `imu0`/`pose0`/`twist0` input is never used, whatever it is called.

## Robot Types

`robot_type` values: `humanoid` · `legged` · `aerial` · `underwater` · `surface_vessel` · `mobile_manipulator` · `arm` · `mobile_base` · `unknown`

## Detection Rules (applied in strict order)

1. **Humanoid** — specific platform package name (NAO, Atlas, Valkyrie…) **or** ≥ 4 URDF joints with torso/neck/shoulder/elbow patterns. Generic terms like "walking"/"balance" are intentionally excluded (too broad).
2. **Legged** — specific quadruped/hexapod package name (Spot, Go1, ANYmal…) or ≥ 4 URDF joints with FL/FR/RL/RR leg naming.
3. **Aerial / underwater / surface\_vessel** — platform-specific package names or source keywords.
4. **Mobile manipulator** — both mobile-base *and* arm signals present.
5. **Arm** — arm/gripper/MoveIt package or ≥ 3 non-wheel URDF joints.
6. **Mobile base** — velocity topics (`/cmd_vel`) or Nav2 present, or explicit diff-drive/Ackermann packages.

**If detection is wrong:** `profile scan --robot-type <type>` to override. `robot_type_evidence` always shows what matched.

## Velocity Limits

`summary.safety_limits.binding.linear_x` → `--max-vel` ceiling; `.angular_z` → `--max-ang` ceiling (RULES-MOTION.md Rule 3). `binding.linear_y` is set for holonomic robots. `sources` lists every config file that contributed a limit. Use `summary.launch_files` to see available launch files; load any one's full detail with `profile show --section <filename>`. A missing `default` key in `launch_args` means the argument is required with no declared default.
