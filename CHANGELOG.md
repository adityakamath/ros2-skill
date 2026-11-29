# Changelog

All notable changes to ros2-skill will be documented in this file.

## [Unreleased]

### Added
- `follow`: keeps a visual target centred and at a distance (`--distance`, or `--keep-centered`), forward, strafe and turn blended into one smooth command through `topics publish-stream`. Targets: `--color` / `--hsv`, `--shape` (alone or inside a colour), `--marker aruco|apriltag [--marker-id]`, `--template IMAGE`, or your own `--detector FILE.py:FUNC`. Distance from depth, else `--size`, else the floor line (`--camera-height`). `plan` understands "follow the purple box at 0.25 m for 30 s".
- `topics publish-stream <topic> --max-vel V --max-ang W`: publishes velocity commands read from stdin (`{"vx","vy","wz"}` per line) at 20 Hz with clamping, the safety validator, the obstacle stop (linear motion is cut, turning continues, resumes when clear), one motion command at a time and `estop`; end of input, `--duration` or silence for `--idle-timeout` zeroes the robot. For smooth following and visual servoing from an outside loop; RULES-MOTION Rule 26 has what a tracking experiment on LeKiwi (a purple box, held by hand) taught.
- Obstacle stop on every base command with a linear velocity (`plan --run`, `topics publish-until|publish|publish-sequence`, `nav2 move-timed`): the whole path the command sweeps is checked in every LaserScan, PointCloud2 and depth image the profile lists, and a running collision monitor is watched. No motion without a fresh sensor looking that way, a stop short of an obstacle, a stop when any watching sensor is lost. **Behaviour change:** linear base motion is refused when the profile knows no usable range sensor, and a guarded `topics publish` without a duration is zeroed after 0.5 s. Flags `--obstacle-stop`, `--until-obstacle`, `--robot-radius`, `--no-obstacle-stop`. It does not cover turning on the spot or Nav2 goals and is not safety-rated.
- `plan` verbs "drive/back up/strafe <direction> until obstacle", with an optional gap ("30 cm from the wall") and distance limit (10 m by default). An obstacle ends a `plan --run` with a normal stop, not a latched e-stop.
- `profile context`: creates or updates the profile and prints the robot in one compact answer; SKILL.md runs it while the skill loads, so the agent has it for the whole session. The scan now records range sensors, footprint radius and collision monitor (`summary.obstacle_sensing`); `profile set-obstacle` stores corrections across rescans (`--add-source`, `--no-sensors`, `--ignore-source`, `--radius`, `--max-height`).
- `profile context` never makes the skill wait for a workspace scan (130 s and more on a large workspace): when sources changed it answers at once from the existing profile (`profile_refreshing`) and rescans in the background, and a missing profile is built in the background (`profile_problem` says so); `profile context --wait` waits. A motion command never scans: an older profile gets obstacle sensing from what it and the running graph hold. `profile context` also starts the fast daemon (it is in the auto-start list).
- The fast daemon starts itself in the background on the first `snapshot`, `look`, `preflight motion`, `stop`, `publish-until` or `plan --run` (that command takes the normal path), exits after 30 idle minutes, and is not started with `ROS2_SKILL_NO_AUTOSTART=1` or `ROS2_SKILL_NO_FASTD=1`. `daemon-fast start` still runs it until `daemon-fast stop` (`--idle-minutes N` adds an idle exit). A kept velocity/odometry hub is rebuilt when the robot stack restarts underneath it.
- Moves hosted by the fast daemon: `topics publish-until` (distance or `--rotate`), `stop` and `preflight motion` run inside the daemon (warm publisher and odometry subscription) and, because the CLI never imports rclpy for them, `plan --run` starts moving 0.15 s after the command instead of 1.2 s (a 0.1 m move: 2.3 s wall, 4.65 s originally). Halting is tied to the CLI's socket (Ctrl-C, `kill`, `kill -9`), to `estop`/`stop`, and to the controller's `cmd_vel_timeout` if the daemon dies. `ROS2_SKILL_NO_FASTD=1` disables it. See RULES-MOTION.md.
- `notes remember|recall|forget`: free-form robot memory in `.artifacts/notes.json` (outside every profile, so it survives profile switches). `nav2 place save --snapshot` stores a camera frame with the place.
- `braking measure|show|clear`: measures the base's coast distance with the slow-down zone off and stores the deceleration; `publish-until` uses it instead of the 0.5 m/s² default.
- `plan` verbs that fold turns together: "rotate 90 degrees" (direction optional or trailing), "turn around", "undo that" / "rotate back" / "go back", "report the battery", "is the path ahead clear", "what is around me", "look at X", "remember that ...", "what do you remember about X".
- `publish-until` reports `slow` when a move finished but took over twice its cruise time (a limiter was cutting the speed).
- Cancellation: `estop`, Ctrl-C and `kill` now unwind a running command so its zero-velocity burst runs; a Nav2 goal in progress is cancelled; `mission cancel` interrupts the step in progress; `plan --run` reports `cancelled`. Shared helpers `spin_until` and `uninterruptible` in `ros2_utils`.
- `tests/sim_ci.sh` and `.github/workflows/sim.yml`: smoke tests (including a move and an estop interrupt) against lekiwi_ros2 in headless MuJoCo, nightly and on motion-path changes. The script passes 10/10 locally against `sim:=true`; the workflow itself has not run on GitHub.
- `snapshot`: one read-only call for LiDAR sectors, pose, tilt, battery, ToF, depth at the centre pixel, wheel speeds, e-stop/mode state, controllers, Nav2 nodes and diagnostics. About 2 s as its own process, 0.3 s when the fast daemon is running (it keeps the sensors subscribed).
- `look [--diff S]`: captures the colour camera (profile rotation applied) and, with `--diff`, a second frame S seconds later with a change verdict computed in code. 0.35 s with the fast daemon.
- Failed or timed-out moves report why when a limiter (collision monitor, smoother) cut the speed (`limited_downstream`, `cause`), and `plan --run` stops normally instead of latching the e-stop in that case.
- Silent camera/depth streams report the toggle/enable services under their namespace.
- `doctor --issues`: lists the incompatible QoS pairs behind a `QoSCompatibilityCheck` warning.
- `plan` verbs: "save this spot as X", "list places", "delete place X", "save the map as X", "take a picture", "snapshot", and steps joined by "and".
- The pre-motion check reads e-stop, drive mode and battery from the fast daemon when it is running (about 1 s faster to first command).
- `plan "<goal>" --run`: executes a plan in one process (mode switch, pre-motion check, command, stop, verify) with the profile's limits. "Move forward 1 m at top speed" goes from prompt to first wheel command in about 1.8 s instead of about 19 s (measured on LeKiwi, mostly by replacing five agent round trips with one). "at top speed" / "at 0.1 m/s" phrases.
- `stop`: routine, non-latching stop (zero velocity everywhere, waits until stationary, reports the final position). `estop` is for failures and emergencies; `plan --run` uses `stop` after normal moves and `estop` after a failed step.
- `plan "<goal>"`: compiles goals (move/strafe/turn, go to place or x,y, patrol, look around, record waypoint, save map) into CLI commands with computed units, timeouts and limits. Executes nothing.
- `services state`: current state of SetBool toggles (e-stop, twist switch) from replayed introspection events.
- `nav2 mission run|pause|resume|cancel|status`, `nav2 place save|list|go|delete`, `safety show|set-velocity|set-geofence|validate|heartbeat`, `profile set-safety-overlay|set-context`.
- `preflight motion --source teleop|nav2`: also reports e-stop, drive mode, battery and `blocked_by`.
- One motion command at a time (lock file); `estop` interrupts the running command.
- `references/GUIDES.md`; `COMMANDS.md` generated from the parser; `pytest --live` and `--sim`.

### Changed
- Fewer script files (47 to 43): the stop-condition tracker (`ros2_condition`), the one-motion-at-a-time lock (`ros2_motion_lock`) and `braking` (`ros2_braking`) moved into `ros2_motion_core`; named places (`ros2_places`) and `notes` (`ros2_notes`) became `ros2_memory`. Behaviour and command names are unchanged; the modules stay free of rclpy. Import time is the same (about 7 ms for the ros2 modules of a typical command).
- `plan --run` is about 0.8 s faster end to end (4.65 s to 3.9 s for a 0.1 m move): argparse no longer does gettext lookups (about 0.1 s per call, including daemon-served calls: `snapshot` 0.31 s to 0.26 s), `publish-until` skips its discovery node when the plan passes message types, `stop` overlaps its odometry read with the zero burst, and the burst after `publish-until` is 0.2 s instead of 0.5 s.
- `plan --run` refuses a goal if any part is not understood; before, it silently ran the parts it understood.
- The pre-motion check re-reads odometry up to twice when the first sample is just above the stationary threshold (noise at rest peaks at 0.0099 rad/s); a moving robot still blocks.
- Start-up: `plan` no longer imports `ros2_nav2` (and rclpy) just to list places, and a profile is no longer deep-copied twice per command (`load_profile_record(readonly=True)`): `plan: start` is 0.1 s instead of 0.3 s, a compile-only `plan` 0.25 s.
- Start-up cost: one rclpy init per process (nested `ros2_context` shares it), no live parameter sweep in `publish-until` when a profile is loaded (about 2 s), profile reads cached per process, pre-motion state reads overlap the controller query. `ROS2_SKILL_TRACE=1` prints phase timings.
- `SKILL.md` cut to about 130 lines and the rule files condensed; frontmatter reduced to what Claude Code reads.
- `estop` engages the SetBool e-stop service (never a Trigger toggle) and zeroes every velocity topic.
- Agents hand `launch`/`run`/`kill` commands to the user instead of running them.
- Profile scan reads wildcard `/**/` node keys, toggle/joystick service configs, `hardware.yaml` and teleop-scale limits, skips driver-submodule examples, and runs about twice as fast.
- Removed the mock-only mission executor, result schemas, goal compiler and telemetry modules.

### Fixed
- Depth image readings nearer than 0.30 m are no longer used by the obstacle stop: the Gemini 2's floor is noise there (4-5 cm above the plane, flickering in clusters of up to 140 points), which stopped every move after a few centimetres. A 5 cm object is the same height as that noise, so a low box is not reliably seen by the depth camera alone (documented in Rule 25).
- `plan` understood neither "...till you encounter an obstacle and then stop" (a trailing "and" before "then" broke the match) nor "stop" as a step; "stop" (also halt, stay put, stand still) is now a step that runs the verified stop.
- Obstacle stop distance: an obstacle is what is within the clearance (0.15 m by default) of the footprint's edge, at any speed. Before, the stop distance grew with speed (reaction time and braking distance on top of the clearance, plus a 3 cm footprint margin), so on the floor a box 0.385 m from the robot's centre at 0.1 m/s counted as an obstacle. The measured braking no longer feeds the obstacle stop (it still sets the slow-down zone of `publish-until`).
- Obstacle stop, from the review of #51: every spelling of Twist/TwistStamped is guarded (`geometry_msgs.msg.Twist` was not); cloud thinning no longer drops every return of a narrow obstacle between kept columns (the step never divides the row width); depth pixels that see the robot's own cover give no coverage; a view that arrives more than 1 s old (header stamp against the ROS clock) cannot authorize motion; a collision monitor `invalid source` stop is a sensor fault, not an obstacle reached; the late-obstacle projection starts when the move starts, not while arming; derived topics such as `/slam_toolbox/scan_visualization` are not range sources.
- Profile, from the same review: writes are locked and settings made by a person survive a scan, `set-obstacle` and live-source merges can no longer overwrite each other, a rescan keeps the stored package filter (an empty one stays empty), the odometry topic is an `odom` input or the known output and never `imu0`, and text in the context is flattened and length-bounded.
- Profile (review of #51, second round): the read-modify-write commands (`annotate`, `set-camera-rotation`, `set-safety-overlay`, `set-context`) hold the profile lock, so they edit the latest profile; a full scan and `rescan` take annotations and overrides from the file as it is when the new profile is written (before, a `set-obstacle` made during a scan was overwritten by the copy read at its start); two sessions loading the skill together start one background scan, not two; a section built quickly by a motion command is marked `incomplete` and replaced by the next `profile context` scan; `odom_topic` no longer falls back to any fusion input whose topic name contains `odom` (an `imu0: /odometry/imu` is not odometry).
- `plan`: the stricter of two distance limits holds; a guard stop that does not confirm the robot is stationary escalates to `estop`. `publish-sequence` withdraws the last velocity command when a later step has none. `--dry-run` reports what the obstacle stop would do instead of failing.
- A new node's first graph query returned an almost empty graph (only `/parameter_events` and `/rosout`) while discovery was still running, so `estop` could report "no velocity topic" and `topics list` looked empty (seen with DDS in CI). It now waits up to 2 s, once per node, when the graph looks that empty.
- `nodes kill` fell back to signalling every process whose command line contained the node name (`/camera` also matched `camera_info`). It now requires the exact node name and namespace, and reports `killed: false` when no process matches, even if the node is not visible in the graph.
- `nodes kill` now follows rcl's remapping, which I checked against rcl itself with throwaway nodes: the first applicable `__node`/`__name`/`__ns` rule wins, a name rule's target is the name the node was created with, a namespace rule's target is its final name, and `-r` flags outside a `--ros-args ... --` section (`grep -r __node:=x`) are not remaps. A process whose executable merely starts with `python` is no longer taken for a `python3 script` launch, and an un-remapped node is recognised by its own `AMENT_PREFIX_PATH` (read from `/proc/<pid>/environ`), not the CLI's.
- `nodes kill` never matches a process whose command line has a name rule aimed at a name other than its executable's (the node's original name is not visible there), and the single-beam guard also catches signed indices (`ranges.-1`).
- `nodes kill`: a trailing slash (`/ns/camera/`) is ignored and an empty name is rejected; a node that already exited reports `node_gone: true` instead of an error; "found the process but could not signal it" (permission) is reported separately from "no process matches".
- `publish-until --above/--below/--equals` on a single LiDAR beam (`--field ranges.N`) is refused unless `--allow-single-beam` is given: one beam is not an obstacle stop.
- A test keeps the "SKILL.md hard constraint N" references in the rule files pointing at a real constraint.
- "Drive until an obstacle" was documented as `--field ranges.0 --below`, which watched a single LiDAR beam; the obstacle stop above replaces it.
- Docs: the commands reserved for the user were listed differently across files. SKILL.md hard constraint 1 now holds the full list (adds `run restart|kill`, `component kill`, `launch foxglove`, `foxglove start|stop`, `nodes kill`) and the other files point to it.
- The fast daemon's cached odometry never expired: the pre-motion check could read a stale "stationary" message from a dead publisher. It now rejects readings older than 1 s.
- `estop` interrupting a running command left the zero-velocity burst unsent: rclpy's own SIGINT handler had already invalidated the publisher ("publisher's context is invalid"). A background job started from a non-interactive shell also ignored SIGINT entirely.
- A `nav2 rotate` / `nav2 go` that timed out left its goal running (the robot kept spinning); it now cancels the goal and zeroes velocity.
- `nav2 move-timed` sent no zero burst when interrupted; `mission cancel` only took effect between steps.
- `publish-until` leaked its publisher and monitor nodes; a second move in one `plan --run` warned about duplicate node names.
- `topics capture-image` swapped red and blue for `rgb8`/`rgba8`/`bgra8` raw images (cv2 writes BGR).
- `topics publish` without `--msg-type` skipped the safety velocity limit; untyped Twist/TwistStamped payloads are now checked.
- `nav2 map save` reported `success: false` for a successful slam_toolbox save (its result code 0 means success).
- `nav2 place save` failed without `/amcl_pose`; it now falls back to the profile's odometry topic (frame `odom`) and records the topic actually used.
- `tf validate` (and the other `tf` commands that build their own node) failed with `module 'rclpy' has no attribute 'node'`.
- `logs query --after -30s` (as documented) was rejected by argparse; relative times are now accepted.
- `topics hz --duration` printed a thread traceback on stderr at exit.
- Plan step results include a service reply's message.
- `plan` understands "back up" / "reverse" / "backwards".
- `logs query` / `node-summary` returned nothing for `ros2 launch` logs (wrapped lines with a process tag and ANSI colour), and the default run could be an empty one.
- Ints in float message fields (`{"z": 0}`) aborted the process.
- `nav2 cancel` left non-NavigateToPose goals running and sent Twist to TwistStamped topics.
- `nav2 mission`/`nav2 place` had no handler; `topics diag` crashed on byte levels; `topics hz|bw|delay` missed best-effort publishers; `topics subscribe` QoS mismatch.
- Zero header stamps in published `TwistStamped` are filled with the current time.
- JSON stdout stays clean when the zenoh RMW logs to stdout.

---

## [1.0.8] - 2026-05-20 (updated 2026-07-08)

Nav2 navigation, Foxglove Bridge management, robot power lifecycle commands, map lifecycle, and several quality-of-life improvements. **Note:** foxglove, system, and nav2 map/mode/localize commands are implemented and unit-tested but not validated on real hardware.

### New Commands

- `foxglove start/stop/status` — tmux lifecycle management for `foxglove_bridge`
- `system battery` / `system shutdown` / `system reboot` — battery health check plus confirmed power lifecycle commands
- `nav2 go` / `cancel` / `status` / `go-waypoints` / `initial-pose` / `rotate` / `move-timed` / `costmap-clear` — higher-level motion, status, and recovery utilities
- `nav2 map list/save/load/delete` — map artifact lifecycle helpers for Nav2 workflows
- `nav2 mode get/set` and `nav2 localize` — SLAM/AMCL mode orchestration and relocalization
- `params exists` and `params get-all-nodes` — parameter existence and cross-node lookup helpers
- `actions status` — one-shot action status inspection with readable state names
- `doctor diagnostics` — structured hardware diagnostics view from `/diagnostics_agg`
- `topics classify` — semantic topic-role classification with capability flags
- `daemon-fast start/stop/status` — persistent rclpy fast path for lower-latency hot commands
- `preflight motion` and `preflight joint-command` — combined runtime readiness checks before movement/joint commands
- `profile set-camera-rotation` — camera rotation override mapping for image capture
- `services info --verbose` — richer service introspection on supported distros
- `topics bw` — multi-topic bandwidth monitoring, including `--all`
- `nodes kill` — confirmed node termination with lifecycle-first shutdown and fallback

### Changes

- **Topic I/O ergonomics:** `topics subscribe`/`echo` gained `--max-bytes`, `--throttle-rate-ms`, and capped-output fields.
- **Image capture:** `topics capture-image --inline` adds base64 payload output; profile-driven rotation overrides are now applied first and reported via `rotation_source`.
- **Actions and interfaces:** `actions cancel` supports `--goal-id`; `actions list` clarifies indeterminate active-goal state; `interface show` adds recursive depth expansion.
- **Publishing safety:** `topics publish`, `publish-sequence`, and `publish-until` gained `--dry-run` validation.
- **Parameter workflows:** `params set` supports multi-pair updates and type coercion; `params get-all-nodes` and `params exists` were added.
- **Profile scan quality:** fixed `--name` default handling and expanded limit extraction (URDF params, joint limits, homing offsets) with deduplicated merge behavior.
- **Context output:** `context --include-schemas` optionally appends per-type field schemas.
- **Service and bandwidth tooling:** `services info --verbose` and `topics bw` were extended for richer diagnostics.
- **Fast-path execution:** hot commands can use the persistent fast daemon first, with unchanged fallback when unavailable.
- **Pre/post-action verification:** `estop`, `control switch-controllers`, `lifecycle set`, and `params set` can verify outcomes in-process.
- **Robot profile enrichment:** scan output now includes static `joint_command_topics`, `imu_topics`, and `gps_topics`; sensor keyword detection was expanded.
- **`doctor --exclude-packages`:** now also skips `PlatformCheck`.
- **Compatibility and internals:** added distro helper utilities, Python 3.9 typing compatibility, and standardized non-zero exit on JSON `error` responses.
- **Docs and compliance:** AGENTS/COMMANDS guidance was refreshed (battery preflight, spatial memory, Nav2 workflow), and agentskills.io packaging/eval artifacts were added.

### Fixes (2026-07-07)

- **Camera auto-rotation** — `topics capture-image` was not applying the expected rotation for cameras whose URDF mount joint only encodes the REP-103 optical-frame convention; fixed via the new `set-camera-rotation` override mechanism above
- **`tf lookup` / `tf echo` / `tf monitor`** — replaced a single fixed `spin_once` with spin-until-found (matching `tf list`'s already-correct pattern); switched `node.get_clock().now()` to `rclpy.time.Time()` to avoid extrapolation errors; fixed an operator-precedence bug in `tf monitor`'s reference-frame auto-discovery that could pick up a nested `parent:` line instead of a top-level frame name
- **`tf static`** — was completely non-functional: missing the `ros2 run tf2_ros` executable prefix (confirmed via `which`), and its session was untracked/unkillable; both fixed
- **`nav2 costmap-clear`** — was calling the wrong hardcoded service type (`std_srvs/srv/Empty`); the real type is `nav2_msgs/srv/ClearEntireCostmap` (confirmed via `ros2 service type`); fixed and verified live
- **`nav2 status`** — `collision_monitor: null` was ambiguous (couldn't distinguish "not running" from "running but no recent state-change message"); added `collision_monitor_publisher_present` and an explanatory `collision_monitor_note`
- **Robot profile** — fixed a crash in `_extract_ros2_control_config()` on Nav2's integer `type: 0` controller-manager field (missing type guard, hit on live scans)

### Security (2026-07-07)

- **Command injection** — `launch new`, `run new`, `component standalone`, `foxglove start`, and `tf static` built their tmux/bash commands via nested shell-string interpolation (tmux single-quote wrapping a `bash -c` double-quoted string, itself inside a `shell=True` call); a value containing an embedded single quote could break out and run arbitrary commands. Confirmed exploitable with a crafted `map_name:=x'; touch /tmp/PWNED; echo '` payload. Fixed universally by writing the command to a script file (`.launch_scripts/`) and executing it by path instead of interpolating strings — `shlex.quote()`/`shlex.join()` alone does not fix this, since it's correct for one shell-parsing pass but the string here is parsed twice

### Performance (2026-07-07)

- **Persistent fast daemon** (`ros2_fastd.py`, new) — a long-lived background process holding one warm rclpy node and a persistent TF buffer, reachable over a Unix domain socket; used automatically (with safe fallback) by the ten commands listed above
- **Lazy rclpy import** — `ros2_utils.py` previously imported `rclpy`/`Node`/qos types unconditionally at module load time (~0.9s), paid by every single CLI invocation regardless of whether the fast daemon handled the request; now deferred to first actual use. `ros2_cli.py`'s dispatch table was similarly changed from eager `from ros2_X import ...` for all ~25 command modules to lazy `importlib`-based resolution of only the one module a given command needs. Net effect: `ros2_cli.py`'s own import time dropped from ~0.72s to ~0.10s
- **Internal** — consolidated five duplicate wait/call/retry service-call loops (`ros2_control`, `ros2_param`, `ros2_nav2`, `ros2_lifecycle`, `ros2_service`) into one shared `call_ros_service()` in `ros2_utils.py`
- **`nodes kill`** — replaced `pkill -f`, which hangs indefinitely on this host, with a direct `/proc` scan + `os.kill()`; also capped the lifecycle-shutdown probe at 2s (was up to the full `--timeout`, default 10s) and made the post-kill verify loop reuse one rclpy session (or the fast daemon) instead of re-initializing per poll
- **`tf monitor`** — fixed an unhandled exception from `all_frames_as_yaml()` crashing the whole command instead of returning a clean error
- **`launch kill` / `run kill` / `component kill` / `foxglove stop`** — `kill_session()` used a bare `tmux kill-session`, which sends SIGHUP; `ros2 launch` only handles SIGINT/SIGTERM to run its shutdown sequence, so hardware interface cleanup (e.g. releasing servo torque) was silently skipped, leaving motors locked after a kill. Now sends Ctrl-C (SIGINT) first and waits up to 10s for graceful exit before falling back to a hard kill. Confirmed live on hardware.

---

## [1.0.7] - 2026-05-12

Robot profile system, log introspection, and several quality-of-life improvements.

### New Commands

- `context` — compact session-start snapshot: topics (capped at 50), services, actions, and nodes in one call
- `profile scan [--workspace PATH] [--name NAME] [--allow-live] [--robot-type TYPE]` — static-first workspace scan; walks `src/`, queries ament index, parses launch / URDF / YAML; writes `.profiles/<robot>_profile.json`
- `profile show [--section <launch-filename>]` — load saved profile; returns `summary` + `annotations` + section list; `--section` for progressive disclosure
- `profile rescan [--launch-file F]` — full rescan or fast partial rescan for a single launch file
- `profile list` — list all saved profiles
- `profile annotate "note"` — append a free-text note; persists across rescans; shown at every `profile show`
- `launch new --param key:=value` / `--config-path PATH` / `--preset NAME` — inline params, YAML config, and preset loading; duplicate session detection included
- `pkg create <name>` — scaffold a new ROS 2 package (`--build-type`, `--dependencies`, `--node-name`, etc.)
- `logs list-runs` / `logs query` / `logs tail` / `logs node-summary` — log introspection without a live graph; reads `~/.ros/log/`; relative (`-30s`, `-5m`) and absolute time filters
- `topics echo-once <topic>` — subscribe, return first message, exit
- `topics depth-point --topic T --u U --v V` — depth at pixel (u, v); 16UC1 and 32FC1; returns `{depth_m, invalid, encoding}`

### Changes

- **Robot profile — sensor mounts:** `summary.sensor_mounts` lists sensors and actuators from URDF (`camera`, `depth_camera`, `lidar`, `imu`, `sonar`, `gps`, `gripper`) with `{joint, link, sensor_type, xyz, rpy}`; visual sensors carry `image_rotation_deg`
- **Robot profile — type detection:** token-level package matching; `robot_type_evidence` and `robot_features` added to `summary`; `--robot-type TYPE` override on `scan` and `rescan`
- **Robot profile — drive / kinematics:** `drive_type`, `kinematics`, `cmd_vel_topic`, `odom_frame_ids`, `hardware_interfaces`, `lidar_config`, `camera_configs`, `localization_config`, `nav2_config`, `teleop_config`, `estop_config`, `tf_frames`, `launch_configurations`, `active_controllers`
- **Robot profile — extended config:** `controller_plugins`, `mock_hardware_available`, `maps`, `sensor_filter_pipeline`, `imu_config`, `package_dependencies`
- **Robot profile — workspace scoping:** `--packages <pattern>` separates `primary_packages` from `dependency_packages`; `pkg_filter` stored in profile for rescan reuse
- **Robot profile — null elimination:** absent fields are omitted entirely (never `null`, `[]`, or `{}`); a missing key means "not detected"
- **Robot profile — unified launch args:** `detail.<file>.launch_args` merged to `{arg: {default, choices?, description?}}`; AST defaults + runtime-resolved overrides; `launch_arg_choices` key removed
- **`topics capture-image`:** profile-aware; applies `cv2.rotate()` from `sensor_mounts.image_rotation_deg`; output adds `profile_applied` and `image_rotated_deg`; `--no-profile` to bypass
- **`topics list` / `ls`:** default cap 50; `--limit N` added; output adds `truncated` and `total` when capped
- **`params get`:** multi-key — `params get /node key1 key2` returns `{parameters: {key: {value, exists}}, count}`
- **`topics publish` / `publish-sequence` / `publish-until`:** `--max-vel N` / `--max-ang N` clamp linear and angular velocity before send; clamped axes in `velocity_clamped`
- **`topics publish-sequence`:** auto-hold on exit — 3 zero-velocity messages on completion, exception, or interrupt
- **Path A guards:** `check_topics_find_path_a` / `check_services_find_path_a` rewritten as data-driven tables; velocity, odometry, and e-stop types extracted dynamically from profile
- Shell injection hardening: `shlex.quote()` on all user-controlled inputs
- `RULES.md` split into five domain files (`RULES-CORE`, `RULES-PREFLIGHT`, `RULES-MOTION`, `RULES-DIAGNOSTICS`, `RULES-REFERENCE`); `RULES.md` is now a navigation index
- Session Start Checklist extended to 7 steps: Step 6 = `context`, Step 7 = `profile show`
- Unhandled exceptions serialised as `{"error": "…", "type": "…"}` instead of raw tracebacks

---

## [1.0.6] - 2026-03-24

Completed the component command group, hardened agent self-recovery behaviour, and added vocabulary and rules for bags, camera calibration, log directories, and Nav2 goal preemption.

### New Commands

- `component list` / `component ls` — list all running component containers and their loaded components
- `component load <container> <package> <plugin>` — load a composable node into an existing container
- `component unload <container> <unique_id>` — unload a composable node by its unique ID
- `component standalone <package> <plugin>` — start a fresh container in a tmux session and load the plugin in one step; container named `standalone_<plugin_class>` (e.g. `demo_nodes_cpp::Talker` → `/standalone_talker`)
- `component kill <session>` — kill a standalone container session (`comp_*` prefix); companion to `run kill` and `launch kill`

### Changes

- Fixed `component standalone` container path for `component_container_isolated` (`/{name}/_container`); timeout error now distinguishes alive-but-slow, service at alternate path, and crashed; orphaned sessions cleaned up automatically on failure
- Fixed `--log-level` argument type to prevent `PyLong_Check` assertion failure
- Agent rules: act on CLI `hint` key immediately; autonomous tmux session error recovery table; banned "you may need to…"; background-launch narration banned; session kill routing by prefix
- Bag vocabulary added (`record a bag`, `play back bag`, `bag info`); camera calibration vocabulary row added; log directory resolution added to session-start rules; Nav2 in-flight goal preemption added as companion to Rule 9
- Documentation: `run kill` corrected to `component kill` everywhere; COMMANDS.md, EXAMPLES.md, CLI.md, README.md updated

---

## [1.0.5] - 2026-03-21

Comprehensive self-reliance review. Added introspection commands, hardened safety and motion rules, introduced AGENTS.md, and made the deceleration zone dynamic.

### New Commands

- `bag info <bag_path>` — bag metadata (duration, message counts, per-topic stats); no live graph required
- `component types` — list registered rclcpp composable node types; no live graph required
- `daemon status` / `daemon start` / `daemon stop` — ROS 2 daemon management
- `params find <pattern> [--node N]` — search all live nodes for params matching a substring
- `tf tree` — ASCII visualization of the full TF frame hierarchy
- `tf validate` — DFS cycle detection and multiple-parent checks across the TF graph
- `topics qos-check <topic>` — compare publisher/subscriber QoS profiles; suggests fix flags
- `launch list <keyword>` — find launch files across installed packages by keyword (no keyword = existing session list behaviour)
- `pkg list` / `pkg ls` — list all installed packages; no live graph required
- `pkg prefix <package>` — resolve the install prefix for a package
- `pkg executables <package>` — list executable files provided by a package
- `pkg xml <package>` — output the `package.xml` manifest for a package

### Changes

- `publish-until` deceleration zone auto-computed from kinematics; proximity sensor scan before long motions; velocity-limit scan extended to four sources; QoS auto-matching in `ConditionMonitor`
- Rules: `estop` is a hard preemption; QoS + monitor field pre-flight mandatory; motion ceilings; `publish-until` > 30 s segmented; simulated clock re-verified before every timed command; TF staleness + cycle detection pre-flight; node crash monitoring for commands > 10 s
- Fixes: `scale_twist_velocity` Twist/TwistStamped branching; `cmd_actions_details` None guard; `cmd_version` reports `rclpy_available`; unique per-topic node names
- `AGENTS.md` added — condensed operational guide covering session-start, core rules, movement, and safety

---

## [1.0.4] - 2026-03-14

Added launch, run, and tf commands. Hardened movement safety rules and `--rotate` rotation monitoring.

### Launch Commands

- `launch new <package> <launch_file> [args...]` — run a ROS 2 launch file in a tmux session
- `launch list` — list running launch sessions
- `launch kill <session>` — kill a running launch session
- `launch restart <session>` — restart a launch session
- `launch foxglove [port]` — launch foxglove_bridge (default port: 8765)

### Run Commands

- `run new <package> <executable> [args...]` — run a ROS 2 executable in a tmux session
- `run new --presets <preset>` — apply preset parameters before running
- `run new --params "key:=value"` — set inline parameters
- `run new --config-path PATH` — path to config directory (auto-discovers yaml files)
- `run list` — list running run sessions
- `run kill <session>` — kill a running run session
- `run restart <session>` — restart a run session

### TF2 Commands

- `tf list` — list all coordinate frames
- `tf lookup` / `tf get <source> <target>` — query transform between frames
- `tf echo <source> <target> [--once] [--count N]` — echo transforms
- `tf monitor <frame>` — monitor transform updates for a frame
- `tf static` — publish a static transform (named or positional form)
- `tf euler-from-quaternion` / `tf e2q` / `tf quat2euler` — quaternion → Euler (radians)
- `tf quaternion-from-euler` / `tf q2e` / `tf euler2quat` — Euler → quaternion (radians)
- `tf euler-from-quaternion-deg` / `tf e2qdeg` — quaternion → Euler (degrees)
- `tf quaternion-from-euler-deg` / `tf q2edeg` — Euler → quaternion (degrees)
- `tf transform-point` / `tf tp` / `tf point` — transform a point between frames
- `tf transform-vector` / `tf tv` / `tf vector` — transform a vector between frames

### Skill

- Movement: velocity limit discovery now scans **every running node** (not just controller nodes) — `params list` on all nodes, filter by `max`/`limit`/`vel`/`speed`/`accel`, retrieve each candidate, apply minimum ceiling; conservative defaults 0.2 m/s / 0.75 rad/s if nothing found
- Movement: `--rotate` fixed for negative angles (CW), angles > 180°, and multi-turn rotations; sign of `--rotate` and `angular.z` must always match
- Movement: Case A distance now uses `--euclidean --field pose.pose.position` (frame-independent) instead of a single axis field
- Movement: pre-motion check — read odom twist before publishing; `estop` if robot is already moving
- Movement: odometry rate check before closed-loop; fall back to open-loop if rate < 5 Hz
- Rule 0: mandatory full-graph parameter introspection before every movement command
- Rule 0.1: mandatory session-start checks — `doctor`, simulated time, lifecycle node states
- Rule 0.5: never guess commands or flags; verify in COMMANDS.md then `--help` before use

---

## [1.0.3] - 2026-03-09

Added parameter preset commands, diagnostics monitoring, battery monitoring, and global timeout/retry configuration.

### Global Options

- `--timeout SECONDS` — override the per-command timeout for every ROS 2 call in the session; accepted before any subcommand (e.g. `--timeout 10 params get /node param`)
- `--retries N` — total number of attempts before giving up (default: `1`, i.e. no retry); applies to `wait_for_service`, `wait_for_server`, and async call spin loops across all command handlers
- `_apply_global_overrides(args)` propagates the global values onto per-command `timeout`/`retries` attributes after argparse; commands that have no `--timeout` arg (e.g. `topics list`) are explicitly guarded with `hasattr`

### Internal — Retry hardening

- `future.cancel()` is now called before every retry `continue` in all spin loops (18 sites across `ros2_action`, `ros2_control`, `ros2_lifecycle`, `ros2_param`, `ros2_service`) — prevents stale futures from a timed-out attempt delivering results to the next attempt
- `cmd_actions_send`: moved `wait_for_server` inside the retry loop so server unavailability is actually retried
- `cmd_actions_cancel`: added full retry loop (was missing entirely)

### Topics — Diagnostics & Battery

- `topics diag-list` — list all topics publishing `DiagnosticArray` messages, discovered by **type** (not by name); works with `/diagnostics`, `<node>/diagnostics`, `<namespace>/diagnostics`, or any other convention
- `topics diag` — subscribe to all discovered diagnostic topics simultaneously (or a specific `--topic`); returns parsed status with `level_name` (OK/WARN/ERROR/STALE), `name`, `message`, `hardware_id`, and key-value `values`; supports `--duration` + `--max-messages` for multi-message collection and `--timeout` for one-shot mode
- `topics battery-list` — list all topics publishing `BatteryState` messages, discovered by type
- `topics battery` — subscribe to battery topics; returns parsed state including percentage, voltage, current, charge, and cell details (handles NaN and numeric-to-label conversion for status/health/tech)

### Skill

- Auto-discovery: movement velocity limits, diagnostics, and battery topics are now auto-discovered by scanning the live graph's message types and parameters.

### Parameters — Presets

- `params preset-save <node> <preset>` — save the current live parameters of a node to `.presets/{preset}.json`; uses `ListParameters` + `GetParameters` and writes a plain `{param_name: value}` JSON file
- `params preset-load <node> <preset>` — restore a named preset onto a node via `SetParameters`; reports per-parameter success and failure reasons
- `params preset-list` — list all saved presets from `.presets/`; no arguments; no running ROS 2 graph required
- `params preset-delete <preset>` — remove a saved preset file by name only (no node arg needed); no running ROS 2 graph required
- Presets stored flat as `.presets/{preset}.json` beside the skill directory; use descriptive names like `turtlesim_indoor` to identify node and configuration

### Internal

- Refactored `cmd_params_dump`: extracted `_dump_params(node_name, timeout) -> dict | None` helper so preset-save can reuse the dump logic without going through `output()`
- `resolve_output_path()` now writes to `.artifacts/` (hidden) instead of `artifacts/`

---

## [1.0.2] - 2026-03-07

Added `doctor`, `wtf`, `multicast`, and `interface` commands for ROS 2 system health checking, UDP multicast diagnostics, and interface type discovery.

### Interface

- `interface list` — list all installed interface types across all packages; output groups by `messages`, `services`, `actions` with a `total` count; reads from the ament resource index, no running ROS 2 graph required
- `interface show <type>` — show the field structure of any message, service, or action type; accepts canonical formats (`pkg/msg/Name`, `pkg/srv/Name`, `pkg/action/Name`) and shorthand (`pkg/Name`); output includes `"kind"` (`message`/`service`/`action`) and the appropriate field dicts (`fields` for messages, `request`/`response` for services, `goal`/`result`/`feedback` for actions)
- `interface proto <type>` — show a default-value prototype of any message, service, or action type; unlike `show` (type strings), `proto` instantiates the type so output contains actual default values — useful as a copy-paste template for publish payloads; nested messages are recursively expanded
- `interface packages` — list all packages that define at least one interface type
- `interface package <pkg>` — list all interface types (messages, services, actions) for a specific package

### Doctor / Wtf

- `doctor` — run ROS 2 system health checks via `ros2doctor` entry-point checkers; outputs JSON summary with `passed/failed/warned` counts and per-checker `status` (`PASS`/`WARN`/`FAIL`)
- `doctor hello` — check cross-host connectivity: publishes a `std_msgs/String` on a configurable topic (default `/canyouhearme`) and sends UDP multicast packets to `225.0.0.1:49150`; reports which remote hosts replied via ROS and multicast
- `wtf` — exact alias for `doctor`; same flags (`--report`, `--report-failed`, `--exclude-packages`, `--include-warnings`) and same `hello` subcommand
- Flags: `--report` / `-r` (all reports), `--report-failed` / `-rf` (failed-checker reports only), `--exclude-packages` / `-ep` (skip package checks), `--include-warnings` / `-iw` (treat warnings as failures)

### Multicast

- `multicast send [--group GROUP] [--port PORT]` — send one UDP multicast datagram to the specified group and port (defaults: `225.0.0.1:49150`); returns JSON with `sent` details
- `multicast receive [--group GROUP] [--port PORT] [--timeout SEC]` — listen for UDP multicast packets and return all received within the timeout window (default: 5 s); returns JSON with `received` list, `total`, `group`, `port`, and `timeout`
- Flags: `--group` / `-g` (multicast group, default: `225.0.0.1`), `--port` / `-p` (UDP port, default: `49150`), `--timeout` / `-t` (receive only, default: `5.0`)

---

## [1.0.1] - 2026-03-07

Refactored the CLI into separate domain modules and added two new command domains: lifecycle (managed node introspection and control) and control (ros2_control controller manager operations).

### Architecture

- Decomposed `ros2_cli.py` into domain modules (`ros2_topic.py`, `ros2_node.py`, `ros2_param.py`, `ros2_service.py`, `ros2_action.py`, `ros2_lifecycle.py`, `ros2_control.py`) with shared utilities in `ros2_utils.py`; `ros2_cli.py` now acts as the dispatcher and argument parser only

### Topics

- `topics capture-image` — capture a single frame from a ROS 2 image topic (compressed or raw), save to `.artifacts/`; optional Discord send via `--channel-id` and `--config`

### Lifecycle

- `lifecycle nodes` — list all managed (lifecycle) nodes by scanning for `/get_state` services
- `lifecycle list` / `ls` — list available states and transitions for one or all managed nodes
- `lifecycle get` — get the current lifecycle state of a managed node
- `lifecycle set` — trigger a lifecycle state transition by label (e.g. `configure`, `activate`) or numeric ID

### Control

- `control list-controller-types` / `lct` — list controller plugin types available in the pluginlib registry
- `control list-controllers` / `lc` — list loaded controllers, their type, and current state
- `control list-hardware-components` / `lhc` — list hardware components (actuator, sensor, system) and their lifecycle state
- `control list-hardware-interfaces` / `lhi` — list all command and state interfaces
- `control load-controller` / `load` — load a controller plugin by name
- `control unload-controller` / `unload` — unload a stopped controller
- `control reload-controller-libraries` / `rcl` — reload controller plugin libraries; `--force-kill` stops running controllers first
- `control set-controller-state` / `scs` — activate or deactivate a single controller via `SwitchController`
- `control set-hardware-component-state` / `shcs` — drive a hardware component through its lifecycle (`unconfigured`, `inactive`, `active`, `finalized`)
- `control switch-controllers` / `sc` — atomically activate and/or deactivate multiple controllers in a single `SwitchController` call; `--strictness STRICT|BEST_EFFORT`
- `control view-controller-chains` / `vcc` — generate a Graphviz DOT diagram of loaded chained controllers, render to PDF in `.artifacts/`, optionally send to Discord
- `control configure-controller` / `cc` — explicitly configure a loaded controller (`unconfigured → inactive`) via the `ConfigureController` service; surfaces `on_configure()` errors that `SwitchController`'s silent auto-configure hides

### Fixes

- `control set-hardware-component-state` (`shcs`) — fixed `AttributeError`: response field is `state` (not `actual_state`) in all distros; `actual_state` key still present in JSON output
- `lifecycle set` — four-level fuzzy matching so any short form resolves to a full transition label: (1) exact, (2) suffix (`shutdown` → `unconfigured_shutdown`; `success` → `on_configure_success`), (3) prefix (`unconfigured` → `unconfigured_shutdown`; `on_configure` → `on_configure_success`), (4) substring (`configure` → `on_configure_success`); all four levels are generic for every transition, not only shutdown

### Utilities

- `resolve_output_path()` added to `ros2_utils.py` — shared helper for `--output` arguments; plain filename → `.artifacts/` (created if absent), explicit path → used as-is

---

## [1.0.0] - 2026-03-01

Initial release of ros2-skill — an adaptation of [ros-skill](https://github.com/lpigeon/ros-skill) redesigned for direct local ROS 2 communication via rclpy instead of rosbridge.

### Topics

- `topics list` / `ls` — list all active topics
- `topics type` — get the message type of a topic
- `topics details` / `info` — publishers, subscribers, and QoS for a topic
- `topics message` / `message-structure` / `message-struct` — introspect message field structure
- `topics subscribe` / `echo` / `sub` — collect messages; `--duration` + `--max-messages` for batch collection
- `topics publish` / `pub` / `publish-continuous` — single-shot or timed publish at `--rate` Hz
- `topics publish-sequence` / `pub-seq` — publish a sequence of messages with per-step durations
- `topics publish-until` — publish while monitoring a separate topic; stops when a condition is met (`--delta`, `--above`, `--below`, `--equals`); `--euclidean` for N-dimensional distance across multiple fields
- `topics hz` — measure publish rate (rate, min/max/std_dev of inter-message intervals)
- `topics bw` — measure topic bandwidth (bytes/s, bytes per message)
- `topics delay` — measure end-to-end latency via `header.stamp`
- `topics find` — find all topics publishing a given message type

### Nodes

- `nodes list` / `ls` — list all active nodes
- `nodes details` / `info` — publishers, subscribers, services, action servers, and action clients for a node

### Services

- `services list` / `ls` — list all services
- `services details` / `info` — request and response field structure for a service
- `services call` — call a service with a JSON request
- `services find` — find all services of a given type
- `services echo` — echo service request/response event pairs (requires introspection enabled on the node)

### Parameters

- `params list` / `ls` — list all parameters on a node
- `params get` — get a parameter value
- `params set` — set a parameter value
- `params describe` — describe a parameter (type, constraints, read-only flag)
- `params dump` — bulk-export all parameters for a node as JSON
- `params load` — bulk-set parameters from a JSON string or file
- `params delete` — delete one or more parameters

### Actions

- `actions list` / `ls` — list all action servers
- `actions details` / `info` — goal, result, and feedback structure for an action server
- `actions type` — get the action type of an action server
- `actions send` / `send-goal` — send a goal; `--feedback` streams feedback messages in the output
- `actions find` — find all action servers of a given action type
- `actions echo` — echo live feedback and status messages from an action server
- `actions cancel` — cancel all in-flight goals on an action server

### Utilities

- `version` — detect ROS 2 distro and domain ID
- `estop` — emergency stop; auto-detects velocity topic and publishes zero velocity

---

For the original ros-skill (ROS 1 + ROS 2 via rosbridge), see: [ros-skill](https://github.com/lpigeon/ros-skill)
