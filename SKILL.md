---
name: ros2-skill
description: Operate and inspect a live ROS 2 robot through a JSON CLI (ros2_cli.py). Use for topics (subscribe, publish, camera capture), services, actions, parameters, nodes, lifecycle, ros2_control controllers, closed-loop motion (publish-until), Nav2 (go, rotate, waypoints, places, missions), TF, diagnostics, battery, logs, bags, robot profiles and safety limits. Use whenever the user wants to drive, monitor or debug a robot, even if they don't say "ROS 2".
allowed-tools: ["Bash", "Read"]
metadata:
  author: ["adityakamath"]
---

# ROS 2 Skill

## Writing style (global rule)

Write every response in ASD-STE100 Simplified Technical English. This applies to all text for the user, on every path: progress notes, reports, questions, warnings and errors.

- Use short sentences: 20 words maximum for instructions, 25 words maximum for descriptions.
- Give one instruction in each sentence. Use the imperative ("Start the robot").
- Use the active voice and simple tenses (present, past, future).
- Use one word for one meaning, and use the same word each time. Use simple, common words.
- Keep the articles ("the", "a"). Do not use contractions, idioms or slang.
- Use no more than three nouns together. Use no more than six sentences in a paragraph.
- Put a warning before the step that it applies to. Use a list for three or more items.
- Do not change names, commands, values or JSON from the robot.

Every command is `python3 ${CLAUDE_SKILL_DIR}/scripts/ros2_cli.py <command> [subcommand] [args]` and returns JSON. Below, `CLI` means that prefix. Never call `ros2` directly or run another `scripts/ros2_*.py` file. The path is substituted when the skill loads; the base directory is also shown at the top of the loaded skill. `CLI --help` and `CLI <command> --help` list every command and flag; trust them over memory. Global options go before the command: `--timeout SECONDS`, `--retries N`.

## Robot profile (loaded with the skill)

`profile context` created or updated the profile and printed it here:

!`python3 "${CLAUDE_SKILL_DIR}/scripts/ros2_cli.py" profile context 2>/dev/null || true`

- If it carries `profile_refreshing`, the sources changed and a rescan runs in the background (a few minutes): what you see is the previous scan, which is fine to work with. If `robot` is null and `profile_problem` says the profile is being built, discover live and run `CLI profile context` again after a few minutes (`--wait` blocks until it is done). Loading the skill also starts the fast daemon.
- `launch_managers` and `graph_services` come from the running graph during a scan, so third-party nodes outside the package filter show up. A launch manager entry starts or stops a whole stack: ask the user before you call one.
- This describes the robot and its ROS stack for the **whole session**. Do not run `profile show` or `profile context` again, and do not discover live anything it already says. Run `CLI profile context` once more only after `profile scan|rescan|set-obstacle`, or after a user-run launch with changed sources.
- If the command itself appears above instead of its JSON, or a notice that shell execution is disabled (other agents), run `CLI profile context` once now and keep the answer for the session.

Every task is **resolve → act → verify**:
- **Resolve:** read static facts (topic names, types, limits, frames, controllers, range sensors) from the profile above.
- **Act:** run the command.
- **Verify:** read the post-action state. A zero-error return only means the request was delivered.

## Fast path

The fast daemon starts itself in the background the first time a command that benefits runs (that command runs normally; the next ones are fast) and exits after 120 idle minutes. `CLI daemon-fast start` starts it without the idle exit, `daemon-fast stop` stops it, `ROS2_SKILL_NO_AUTOSTART=1` keeps it from starting itself. It keeps the sensors subscribed and the velocity publisher warm, so `snapshot`, `look`, the pre-motion check and the read-only commands (`topics list|type|details|subscribe`, `services list|type|details|call|state`, `actions list`, `lifecycle nodes`, `nodes`, `tf list|lookup|echo`, `params get|list`, `nav2 status`, `system battery`, and `topics hz` apart from its sample time) answer in about 0.3 s instead of 1-5 s, a closed-loop move (`plan --run`, `topics publish-until`, `stop`) starts in about 0.2 s instead of 1.2 s, and `track` / `follow` start in about 0.6 s instead of 3 s (`ROS2_SKILL_NO_FASTD=1` turns this off). A run that lasts (`follow`, `track --hold`, a long `plan --run`) goes in the background so that you can answer "stop" while it runs: `CLI stop` ends it (zero velocity, the run reports `interrupted`) without the e-stop.

```bash
CLI daemon-fast start
```

**State questions** ("how's the battery", "where is the robot", "what's in front", "is it level", "is the e-stop on", "anything wrong") need one call, not several:

```bash
CLI snapshot            # LiDAR sectors, pose, tilt, battery, ToF, depth at centre, wheels, e-stop/mode, controllers, Nav2 nodes, diagnostics
CLI snapshot --only battery,state      # a subset
```

**Pictures and "what do you see"**: `CLI look` saves the colour frame and prints its `path`; read that file to see it. `CLI look --diff 1` takes a second frame a second later and reports `changed` (compared in code, no need to view both).

**Act first.** Run the one command for the request straight away: no rule files, no `doctor`, no helper scripts for goals the skill covers. Read the rules only after a `blocked`, `ok: false` or warning result.

**Plain goals** ("drive forward 1 m at top speed", "turn left 90 degrees", "go to the dock", "back up 30 cm", "save this spot as dock and list my places", "take a picture"): one call, without reading the rules or the profile first:

```bash
CLI plan "move forward 1 m at top speed" --run
```

It switches the drive mode if needed, runs the pre-motion check, runs each step with the profile's speed limits, stops and verifies. A blocked check means no motion. A failed step ends the run with a `stop` (zero velocity; the report says `cause` and `stop`). The skill never engages the e-stop on its own. A move that finishes but took over twice its cruise time carries `slow` in its step result (a limiter was cutting the speed). If any part of the goal is not understood, nothing runs (`refused`, with `warnings`). `estop`, Ctrl-C or `kill` during a run stops it (`cancelled: true`): velocity is zeroed and a Nav2 goal is cancelled. Report the result in one line (`moved_m`, `ok`, `cause`, `slow`). Only if it reports `blocked`, `ok: false` or warnings, or the goal is not a plain one, load the rules below.

**Driving towards things** ("drive forward until obstacle", "back up until you are 30 cm from the wall", "strafe left until something is in the way, up to 2 m") is a plain goal too. Every base command with a linear velocity (`plan --run`, `publish-until`, `publish`, `publish-sequence`, `nav2 move-timed`) has an **obstacle stop**: it looks along the whole path in every LaserScan, point cloud and depth image the profile lists (and watches a collision monitor that is running), refuses to start towards an obstacle, and stops when something is within 0.15 m of the footprint's edge (`--obstacle-stop METRES` to change it); anything further away is not an obstacle. A move that must end at the clearance (`--until-obstacle`, "until 30 cm from the wall") starts to stop earlier by the coast (`speed × sensor period + speed² / (2 × deceleration)`, from `braking measure` or the default), so it ends at the clearance, not inside it (`obstacle_stop.trigger_m` shows the distance used). It needs no extra call: do not read sensors to decide when to stop. A lone guarded velocity `topics publish` (linear motion, obstacle stop on) is zeroed after 0.5 s; a turn on the spot, or a publish with the obstacle stop disabled, is not, so follow it with `stop`. The result says why it ended (`stopped_by`: `obstacle`, `collision_monitor`, `max_distance`, `sensor_lost`, `no_sensor`), what was there (`obstacle`) and what was watched (`obstacle_stop.sources_used`, `sources_unavailable`); report a source that was unavailable.

Goals that chain in one call: "rotate 90 then take a picture then rotate back", "move forward 0.3 m, take a picture, and report the battery", "turn around", "undo that" / "go back" (reverses the previous move, strafe or turn in the same goal), "is the path ahead clear" / "what is around me" (LiDAR, ToF, depth), "look at the desk", "remember that the dock is by the door", "what do you remember about the dock".

**Battery gate.** Below 15%, or below the robot's own `battery_config.min_operating_voltage_v` while discharging, no motion command runs: `preflight motion` (so `plan --run` and `publish-until`) reports it in `blocked_by`, and the direct `nav2 go|rotate|go-waypoints|place go|move-timed|mission run` commands refuse with `blocked: true`, `battery_percent` and `battery_voltage`. The voltage floor is robot-specific (pack size), so it is read from the profile, which `profile scan` takes from a battery params file that declares `min_operating_voltage_v` (the lekiwi_ros2 `battery.yaml` does); a profile without it is gated on the percentage only. Run `profile rescan` after changing it. An unreadable battery never blocks. The percentage limit is `BATTERY_BLOCK_PCT` in `core/battery.py`; a coulomb-counter percentage can drift (it read 33% when the pack cut out at 10.4 V), which is what the voltage floor guards against.

**Memory:** `CLI notes remember <text> [--tag T]`, `notes recall [words]`, `notes forget <id>`, `notes prune [--dry-run]` (kept across sessions and profile switches; see Configuration notes); `CLI nav2 place save <name> --snapshot` also stores a camera frame with the place.

**Tracking vs following.** *Tracking* finds an object and points the camera at it until it is centred within a tolerance; the base only turns, it never drives. *Following* is tracking plus driving towards the object until it is a defined safe distance away, then keeping that distance. Both turn on the spot to search when the target is out of view, towards the side it left, up to one full turn (`--search-turns N` changes the limit), then stop. `CLI track --color purple [--tolerance 3] [--hold]` ("track the purple box", "point the camera at the aruco marker 7", "find the purple box") ends once aligned, or with `--hold` keeps it centred until `--duration`. `CLI follow --color purple --distance 0.3` ("follow the purple box at 0.3 m") drives to that distance and stays there. Variants of follow: **approach** `--until-reached` ("go to the purple box and stop 0.3 m away", "drive up to the aruco marker 7") ends with success once it is there; **keep distance** ("keep 0.5 m from the purple box", "back away from the purple box to 1 m"): `follow` also backs away when too close by default (at half speed, guarded like any driving); `--no-reverse` only ever drives towards the target. A run stays on the object it first locked onto: three frames in a row are needed to find it (again), and for `--color` its own shade is learned, so other things in the same colour range are ignored (`other_objects_ignored_frames`). An identically coloured object cannot be told apart. Targets for both: `--color`, `--shape`, `--marker aruco|apriltag [--marker-id N]`, `--template FILE`, `--detector FILE.py:FUNC`; `--no-search` turns the search off. "Until I tell you to stop" means a long `--duration` (the plan uses 1800 s, and adds `--hold` to a `track` so it keeps the target centred instead of finishing once aligned); end it by interrupting the run, or with `CLI stop`. `plan "find the purple box and follow it at 0.3 m until I tell you to stop"` runs a `track` and then a `follow`. For another control law, which needs smooth, continuous velocity rather than repeated one-shot moves, pipe `{"vx","vy","wz"}` lines into `CLI topics publish-stream <velocity topic> --max-vel V --max-ang W`. It keeps the limits, the obstacle stop and `estop`, and stops the robot if the lines stop. A holonomic base gets forward, strafe and turn at the same time when following. Read RULES-MOTION.md Rule 26 first. Both refuse to start (`blocked`) when the e-stop is engaged, the twist switch is not on the teleop input, or the battery is below the gate: read the state, fix what you may (switch the mode; never release the e-stop yourself) and run again. The switch can change under you (a gamepad, another client), so if a run sees its target but the bearing never changes, re-read it.

**Stop behaviour (on a stand only):** `CLI stop-check --on-stand` measures the time to stop after a publisher goes silent, that the unselected twist-switch input is ignored, and the e-stop during motion and after release (it engages and releases the e-stop; run it only when the user asks for stop checks).

**Record while moving:** `CLI record -- plan "move forward 0.3 m" --run` (or `--duration S`) reports peaks, end values and stop time of the command, wheel odometry, filtered odometry, IMU yaw rate and joint velocities; `--topics TOPIC:FIELD` adds more.

**Patrol:** `CLI nav2 bt build|run STEP... [--repeat N|--forever]   # x,y[,yaw] or place, spin:DEG, backup:M, wait:S, clear: one Nav2 tree goal
CLI nav2 go-waypoints home dock --loop` goes round between saved places or `x,y` points until `CLI stop` (`--loops N`, `--duration S` to end by itself). Run it in the background. Do not write a loop script for this.

**Show a map:** `CLI nav2 map show [NAME]` renders a saved map (default: the newest) as a PNG; read the `image` path to see it.

**Lost on the map** (Nav2 reports success at the wrong place, or a map was just loaded): `CLI nav2 relocalize [--map NAME]` finds the robot on a saved map from one LiDAR scan, without motion. It returns `pose`, `score`, `map_estimate_error_m` and `confident`; `--apply` sends a confident pose to AMCL. When `confident` is false, turn the robot and try again. It searches the map the stack uses; a result for another map, or while SLAM is mapping, is never `confident`.

**Explore and map:** `CLI explore` shows the next frontier goals (no motion); `CLI explore --run [--save NAME]` drives to them with Nav2 until none are left, sending the next goal `--switch-at` metres before the current one so the base does not stop. It takes new ground ahead by the shortest path, then other new ground, goes back over driven ground only when there is none, and while moving only switches to goals ahead. It ignores lone unknown cells, retries when the planner finds nothing, and gives skipped areas a second chance before ending. `--return-home` ends at the start pose (not after `stop`). Avoidance is Nav2's costmaps (LiDAR, plus the depth camera's low obstacles when the stack runs with `depth_costmap:=true`). Stuck (under 0.2 m in 10 s), it retraces its last 0.6 m on the teleop input and skips that area. It skips areas behind gaps narrower than `--min-gap-percent` of the profile's footprint diameter (150); no footprint radius, no check. It uses Nav2 and falls back to the teleop input if Nav2's navigator or planner is not active (own A* on `/map` without a planner); the collision monitor must be running. It moves the robot: floor only, in mapping mode, in the background.

**Before `explore --run`, always do the pre-motion check:** first set the twist switch to the Nav2 input (`services call <mode_service> '{"data": true}'`), then run `preflight motion --odom-topic <ODOM> --source nav2` (add `--controller <NAME>` if the profile has active controllers). Start the run only when `ready_for_motion` is true. Report the result of the check to the user.

**Braking:** `CLI braking measure` drives two 0.4 m moves with the slow-down zone off and stores the measured deceleration; `publish-until` then uses it instead of the 0.5 m/s² default (`braking show|clear`). Run it once per robot, on the floor it works on.

**An obstacle in the way:** a distance move (`publish-until`, `plan` moves) that the obstacle stop halts part way holds still and carries on once the path has been free for 1 s; after 10 s it ends there (for `--until-obstacle` that is success). `pauses` in the result lists each wait. Set the times from the request: `--wait-clear SECONDS` (0 = end at once, e.g. "stop if anything gets in the way"; longer for "wait until it moves") and `--clear-for SECONDS`, on `publish-until` or `plan`. A move blocked before it starts, a lost sensor and the collision monitor are not waited out.

## Configuration notes

The profile context carries `notes`: known configurations and facts. Keep them current without being asked.

- **Automatic:** `launch new` and `run new` note each new combination of file, arguments and `--env-file` (`note_added` in the result). Test starts are not noted. Do not note these again.
- **You add:** run `CLI notes remember "<one fact>" --tag config` when you find a setup that neither the profile nor the notes hold. Store only a fact that you confirmed: you saw it in a file or in command output, or you repeated the test with and without the change. A fix that worked one time under changing conditions (load, restart) is a guess: report it to the user and do not store it. Examples: a system service that starts a node, a required order of steps, a setting that fixed a failure, hardware or a simulator that differs from the profile. Tell the user in one line.
- **You correct:** when a note is wrong or replaced, run `CLI notes forget <id>`, then store the new fact.
- **Pruning:** each new note removes duplicates and old automatic notes. Run `CLI notes prune` when the list is long. When notes that people or you wrote overlap, merge them into one and forget the others. Do not remove a fact that the user wrote unless the user agrees.
- Never store a password, token or key. Store the path of the file that holds it.

## Combining existing commands

A custom feature that combines commands the skill already has (conditions, retries, waits, "return afterwards") that `plan` cannot do in one call: you choose. Either write a new script, or write a behavior tree that runs those commands, with whatever behavior tree library is available (`py_trees`, for example; check that it is installed, and ask before you install one).
- Each step is a `CLI` command, so that its safety guards apply.
- `stop` ends only the motion command that runs at that moment. The script or tree must end when a command reports `interrupted` or `cancelled`. When the user says stop, kill the script or tree first, then run `CLI stop`.
- `nav2 mission pause <id>` stops the robot at once (the step is cancelled); `resume` sends the goal again, or runs what is left of a timed move or turn.
- `tf lookup SOURCE TARGET` gives the pose of SOURCE in TARGET: the robot on the map is `tf lookup base_footprint map`.
- A stack with no camera (many simulations) cannot `look`, `track` or `follow`: say so. Never move to the real robot for it unless the user asks.
- For navigation only, Nav2 can run a tree itself: `CLI nav2 bt run 1,0 1,1 spin:90 wait:5 0,0 [--repeat N|--forever]`, or your own XML with `nav2 go --bt FILE`.

## Your own scripts

Use a skill command when one does the job. When none does, you may write a script.

- A script for one task goes in `.artifacts/`. Keep it small, and delete it when the task is done.
- It moves the robot only through skill commands, so that the limits, the obstacle stop and `stop` still apply.
- A script is worth keeping only if a later task would use it again. Tell the user first, then add it to the skill:
  1. Add a function or a flag to an existing file that already covers the subject.
  2. Create a new file only when no existing file fits. Be very strict about this.
- A kept function needs a `--help` text, a test, and a line in this file.

## Cleanup

"Clean up", "tidy" or "forget what you do not need" means the data of this skill only: its notes (`notes prune`, `notes forget`) and files that you made in `.artifacts/`.

- Do not edit or delete agent memory, `CLAUDE.md`, project files or any other file outside this skill.
- Ask before you delete a map, a saved place or a profile annotation.
- Report what you found elsewhere that looks old, and leave it.

## Rules to load

Before the first action that the fast path does not cover, read these from `references/`:

| File | Load |
|---|---|
| [RULES-CORE.md](references/RULES-CORE.md) | Always. Conduct, Path A discipline, reporting. |
| [RULES-PREFLIGHT.md](references/RULES-PREFLIGHT.md) | Always at session start. Profile fast-path table, session checks, QoS and lifecycle. |
| [RULES-MOTION.md](references/RULES-MOTION.md) | Before any motion (base, arm or Nav2). |
| [RULES-DIAGNOSTICS.md](references/RULES-DIAGNOSTICS.md) | When something fails, and for the verify-the-effect table. |
| [RULES-REFERENCE.md](references/RULES-REFERENCE.md) | To map an intent to a command. |
| [GUIDES.md](references/GUIDES.md) | Safety policy, missions, places, capabilities, collision-aware pipelines, camera rotation. |
| [PROFILE.md](references/PROFILE.md) | Profile field reference. |
| [COMMANDS.md](references/COMMANDS.md) | Exact flags and output. Large: use `--help` first. |
| [EXAMPLES.md](references/EXAMPLES.md) | Worked walkthroughs. |

## When in doubt, explore the software environment

Do not wait for the user to tell you how a system works. Do not assume a platform or a product. If a task needs something that the profile does not hold (a bridge to an external service, a new node, a new feature), find it yourself:

1. **Packages and executables:** `pkg list`, `pkg executables <pkg>`, `pkg prefix <pkg>`, `launch list <keyword>`.
2. **Live interfaces:** `nodes list|details`, `services list|details`, `topics list|details`, `params list`.
3. **Documentation and source:** read the package README, the launch file and the node source. They tell you the arguments, parameters and environment variables.
4. **Settings:** search for configuration files that define the necessary environment variables. Show only variable names, never values. Pass the file with `--env-file`.
5. **Start and verify:** start only what the task needs (`launch new`, `run new`), then check the node, its topics and its log. A stack with Nav2 is ready only when each lifecycle node is active (`lifecycle get <node>`). A loaded computer can stop the start-up; then use `launch restart <session>`.

Ask the user only for something that you cannot find, such as a password or a key that does not exist on the machine. Save a fact that will be useful again with `notes remember`.

## Hard constraints

0. **Use the skill for each step.** Start stacks with `launch new`, single nodes with `run new`, and stop them with `launch kill` / `run kill`. Use `--env-file FILE` for API keys and other settings: the running tmux server does not see your shell environment. Put `--` before `--ros-args`.

1. **The skill starts and stops the robot stack, and decides by purpose.** When the stack is down and the task needs it, start it (`CLI launch new <pkg> <file> --purpose operate|test`): `operate` when the user wants to use the robot (leave it running across prompts), `test` when it is only for a test or measurement the user asked for. When a test is done, `CLI launch cleanup` kills the stacks started for tests. Never kill a stack the user started, or one started to operate the robot, unless the user asks or it has failed (`launch list` shows `started_by` and `purpose`; a failed stack is restarted). `run new`, `component standalone` and `foxglove` follow the same rule: start what the task needs, leave it running for live operation, remove what was started only for a test. `nodes kill` is only for a node the skill started for a test, or a stuck one the user asked about. Never kill to tidy up after live operation.
2. **Motion** uses closed loop (`publish-until`) when odometry is usable. Always pass `--max-vel` / `--max-ang` from the profile's safety limits. Run `preflight motion` first, and `stop --verify-odom-topic <ODOM>` after every `publish-until` / `publish-sequence` (also after a timeout or error). Details are in RULES-MOTION.md.
3. **Never invent a command or flag.** Check `--help`.
4. **Fix failures yourself** (introspect, correct, retry) before reporting. Report outcomes in one line.
5. **To stop the robot, send zero velocity:** `CLI stop --verify-odom-topic <ODOM>` is what every failure, timeout, cancel or "stop" request gets. Never engage the e-stop yourself; `CLI estop --verify-odom-topic <ODOM>` only when the user asks for it. `estop` engages the robot's SetBool e-stop service (if any), interrupts a running motion command, and zeroes **every** velocity topic. If verification shows non-zero velocity after 5 s (10 s above 20 kg), treat it as critical and escalate. An engaged e-stop is released with `CLI estop --release` as soon as the emergency is over: it sends and verifies zero velocity first and refuses while a motion command runs or the robot is not confirmed stationary. Do not release it by calling the service directly.
6. **Never turn the obstacle stop off** (`--no-obstacle-stop`, `profile set-obstacle --no-sensors`) unless the user asks for that in so many words. When it blocks a move (it does when it knows no range sensor), report why. `profile set-obstacle --radius M | --max-height M | --ignore-source TOPIC | --add-source TYPE:TOPIC` stores what the scan cannot know (kept across rescans); use values from the user, the robot's description or the running graph, never a guess to get past a block. It does not see what no listed sensor sees (a 2D LiDAR sees one height), does not cover turning on the spot or Nav2 goals, and does not replace the e-stop.
7. **One motion command at a time** is enforced: a second `publish-until`, `publish-sequence` or `nav2 go|rotate|move-timed|place go` is refused while one runs.

## Session start

Run once per session (full detail in RULES-PREFLIGHT.md Rule 0.1). The profile is already loaded above.

```bash
CLI daemon-fast start                  # optional: the daemon also starts itself on the first command that benefits
CLI doctor --exclude-packages          # only when something fails or the user asks (about 4 s): not a session-start ritual
CLI context                            # graph snapshot (only if Path B, or you need the graph)
```

If a simulated clock exists (`topics find rosgraph_msgs/msg/Clock`), confirm it advances before every timed command.

**Path A (the profile above names a `robot`):** read static facts from it and do not run `topics find`, `topics type`, `tf list`, `services find` or a `params list` limit sweep for anything it holds. The CLI refuses those calls and names the profile field (`--ignore-profile` overrides, and is logged). Live calls are only for runtime state:

| Need | Key in the profile above |
|---|---|
| Velocity topic / type | `velocity.cmd_vel_topic` / `velocity.msg_type` |
| Odometry topic | `odom_topic` (filtered when configured); `odom_fallback_topic` (raw) if it has no publisher |
| `--max-vel` / `--max-ang` | `limits.linear_x` / `limits.angular_z` |
| TF frames, e-stop service, drive type | `frames`, `sensor_frames`, `estop.service_name`, `drive_type` |
| Joint commands | `joint_command_topics[]` (topic, controller and joint order; always `std_msgs/msg/Float64MultiArray`) |
| IMU, GPS, LiDAR | `imu_topics`, `gps_topics`, `lidar_scan_topic` |
| Range sensors, robot radius, collision monitor | `obstacle_stop` |
| Robot specifics | `velocity.chain` (teleop/Nav2 inputs and `mode_service`), `services`, `toggles`, `hardware_fitted`, `nav2`, `maps`, `launch_files`, `annotations`, `safety_overrides` |
| Always fixed | `/diagnostics`, `/joint_states` |

If a profile value disagrees with the live graph, **stop and report it** (Rule 0.0b); don't search for a replacement. A missing key means live discovery for that one thing.

**Path B (`robot` is null):** `profile_problem` says why no profile could be built. Discover live, or build one with `profile scan --workspace <path>` (`--name <robot>`, or `--packages a,b --name label` for several). `profile context` itself creates a missing profile and rescans when sources changed; otherwise scan only on user request (Rules 0.6, 0.7).

## Core commands

```bash
# Introspection
CLI topics list|find <type>|type <t>|details <t>|hz <t>|bw <t>|diag|battery
CLI nodes list|details <n>;  CLI services list|details <s>;  CLI actions list|details <a>
CLI interface proto <type>              # payload template (always before publishing; never from memory)
CLI tf list|lookup <src> <tgt>|echo|monitor|validate

# Read and publish
CLI topics subscribe <t> --max-messages 1 --timeout 5
CLI topics publish <t> '<json>' --max-vel V --max-ang W            # --dry-run validates without sending
CLI topics publish-sequence <t> '[<move>,<zero>]' '[<secs>,0.5]' --max-vel V --max-ang W
CLI track --color purple|--shape circle|--marker aruco|--template F [--tolerance 3] [--hold]   # find it and point the camera at it (no driving)
CLI follow --color purple|--shape circle|--marker aruco|--template F --distance 0.5 --duration 60   # track it and drive to a safe distance, then keep it
CLI topics publish-stream <t> --max-vel V --max-ang W            # velocity JSON lines {vx,vy,wz} on stdin, 20 Hz, dead-man timeout
CLI topics publish-until <t> '<json>' --monitor <ODOM> --field pose.pose.position --euclidean --delta 1.0 --timeout T --max-vel V --max-ang W
CLI topics publish-until <t> '<json>' --monitor <ODOM> --rotate 90 --degrees --timeout T --max-vel V --max-ang W
CLI topics publish-until <t> '<json>' --monitor <ODOM> --field pose.pose.position --euclidean --delta 5 --until-obstacle --timeout T --max-vel V --max-ang W   # drive until an obstacle (at most 5 m)
CLI stop --verify-odom-topic <ODOM>     # routine stop: zero velocity everywhere, wait until stationary, report final position; never latches the e-stop
CLI topics capture-image --topic <t> --output ${CLAUDE_SKILL_DIR}/.artifacts/<name>.jpg
CLI topics depth-point --topic <t> --u <col> --v <row>

# Pre-motion (one node spin: controller active, robot stationary, plus e-stop, drive mode and battery when the profile knows them;
# `blocked_by` says why ready_for_motion is false and how to fix it)
CLI preflight motion [--controller <NAME>] --odom-topic <ODOM> [--source teleop|nav2]   # omit --controller only when there is no controller manager
CLI preflight joint-command --controller <NAME> --joints j1,j2

# Services, actions, parameters, controllers, lifecycle
CLI services state <svc> [<svc> ...]   # current state of SetBool toggles (e-stop, twist switch); null = never toggled
CLI services call <s> '<json>';  CLI actions send <a> '<json>' --timeout 60;  CLI actions cancel <goal_id>
CLI params list|describe|get|set <node[:param]> [value]
CLI control list-controllers|list-hardware-components|switch-controllers --activate X --deactivate Y --strictness STRICT
CLI lifecycle nodes|get <n>|set <n> configure|activate

# Health, logs, packages, bags
CLI doctor [hello|diagnostics --level warn];  CLI system battery
CLI doctor stack [--topics T ...]       # one call: lifecycle states, topic rates, TF roots / double parents, duplicate nodes
CLI logs list-runs|query --severity WARN --after -30s|tail|node-summary
CLI pkg list|prefix|executables|xml <pkg>;  CLI bag info <file>
```

Use filtered odometry whenever possible. The exception is a robot on a stand (the IMU does not move): add `--on-stand` to `plan`, and use `odom_fallback_topic` (raw) in other motion commands.

`CLI launch test <pkg> <file> [args] [--require-node N] [--bad 'name:=value']` starts a launch, waits until ready, stops it and reports errors, exit codes and leftover processes; each `--bad` list must start nothing.

`CLI plan "<goal>" [--run]` turns a multi-step goal ("move forward 1 m then turn left 90", "go to the dock", "patrol a, b", "look around 4 views", "record waypoint", "save the map") into concrete commands (including twist-switch mode changes when the velocity input changes) with units, signs, timeouts and `--max-vel/--max-ang` already computed, using the profile and saved places. Without `--run` it executes nothing; unknown places or missing capabilities become warnings. With `--run` it executes the steps (see the fast path above).

Pan-tilt, arm and gripper position commands: `preflight joint-command`, publish one `{"data":[...]}` to the profile's `joint_command_topics[].topic`, then read `/joint_states` once to verify.

## Nav2

```bash
CLI nav2 status                                  # check for an active goal first; `nav2 cancel` if one is running
CLI nav2 go X Y [--yaw DEG] [--timeout 120] [--feedback] [--bt FILE]   # --bt: run your own behavior tree XML for this goal
CLI nav2 bt validate FILE                        # static check of a tree (unknown nodes, unbounded retries, motion limits) before using it
CLI nav2 go-waypoints 1.0,0.0 2.0,1.5 [--no-stop-on-failure]
CLI nav2 rotate DEG [--tolerance DEG]            # obstacle-aware, checked against odometry; use publish-until only when Nav2 is down
CLI nav2 move-timed --duration 2 --speed 0.3 [--direction fwd|back|left|right]
CLI nav2 costmap-clear [--layer local|global|both];  CLI nav2 initial-pose X Y --yaw DEG
CLI nav2 cancel                                  # cancels goals and sends a zero-velocity burst
CLI nav2 place save|list|go|delete <name>;  CLI nav2 map list|save|load|delete;  CLI nav2 mode get|set
CLI nav2 mission run --steps '<json>'|--file F;  CLI nav2 mission status|pause|resume|cancel <id>
```

`success: false` also means that Nav2 reported SUCCEEDED but the robot is not at the goal (`odometry`), or not facing it (`heading`). When the planner ignores the goal heading, `nav2 go` and `nav2 bt run` (last step) turn the robot to it (`heading.correction_turns`).

`nav2 go` returns `success`, `status` (4 = SUCCEEDED) and `goal`. `nav2 go` and `nav2 rotate` also check the result: they read odometry before the move and again once the base has settled, and report an `odometry` block (turned vs requested degrees, or end position vs goal, with the tolerance: `--tolerance`, else the profile's Nav2 `yaw_goal_tolerance` / `xy_goal_tolerance`, else 5° or 0.15 m; `tolerance_source` says which) and a `warning` when it is outside. Report that warning to the user; Nav2 saying SUCCEEDED does not mean the target was met. Missions, places, the safety policy (`safety show|set-velocity|set-geofence|validate|heartbeat`) and collision-aware testing are in [GUIDES.md](references/GUIDES.md).

## Files the skill writes

All outputs go inside the skill directory, never `/tmp`:

| Path | Contents |
|---|---|
| `.artifacts/` | captures, mission and place state, heartbeat files |
| `.presets/` | parameter presets, `safety.json` |
| `.profiles/` | robot profiles (and `.lock`, `.scan.json`, `.scan.lock`, `scan.log` while a scan runs) |
| `.fastd/` | `daemon-fast` socket and pid |
| `.mcp/` | `mcp` server state and the optional token (a secret: never print it unless the user asks) |

## Remote clients (MCP)

You run on the robot and call this CLI directly. Do not use the `mcp` commands unless the user asks to give another computer access: `mcp setup`, `mcp install`, `mcp start`, `mcp stop`, `mcp status`, `mcp enable`, `mcp disable`, `mcp token`, `mcp serve`. See the README.
