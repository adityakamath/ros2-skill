# ros2-skill

![Status](https://img.shields.io/badge/Status-Active-green) [![Tests](https://github.com/adityakamath/ros2-skill/actions/workflows/pytest.yml/badge.svg?branch=main)](https://github.com/adityakamath/ros2-skill/actions/workflows/pytest.yml) [![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical%20%7C%20Kilted%20%7C%20Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/kilted/) ![License](https://img.shields.io/badge/License-Apache%202.0-blue)

[Agent Skill](https://agentskills.io) that lets an AI agent (built for Claude Code) operate and inspect a ROS 2 robot through one JSON CLI on top of rclpy. No rosbridge.

```text
agent -> ros2_cli.py -> rclpy -> ROS 2 graph
```

The agent reads `SKILL.md` (short) and loads `references/` on demand. Static facts (topics, limits, frames, controllers, range sensors) come from a robot profile built from the workspace and loaded into the agent's context with the skill; live calls are for runtime state only. Motion is closed loop with velocity limits, a pre-motion check (controller, odometry, e-stop, drive mode, battery), one motion command at a time, an obstacle stop, and an `estop` that works on robots with a twist switch.

## Install

Needs python3, `rclpy`, a sourced ROS 2 environment (Lyrical, Kilted or Jazzy), and `tmux` for `launch`/`run`. Optional: `opencv-python` + `numpy` (`topics capture-image`, `follow`), `requests` (`discord_tools.py`).

```bash
git clone https://github.com/adityakamath/ros2-skill ~/.claude/skills/ros2-skill
source /opt/ros/$ROS_DISTRO/setup.bash
python3 ~/.claude/skills/ros2-skill/scripts/ros2_cli.py version
```

Then ask Claude, e.g. "what topics are there?", "drive forward 1 m", "look around", "stop". The profile is created and kept up to date when the skill loads (`profile context`); `profile scan --name <robot>` builds one by hand. `ros2_cli.py --help` lists every command; [`references/COMMANDS.md`](references/COMMANDS.md) is generated from it.

## Speed

`plan "<goal>" --run` compiles and runs a plain goal in one call. The fast daemon (`daemon-fast`, started automatically on the first command that benefits, 120-minute idle exit, `ROS2_SKILL_NO_FASTD=1` to disable) keeps the sensors and the velocity publisher warm: `snapshot`, `look` and the read-only commands (`topics`, `services`, `actions`, `lifecycle`, `tf`, `params`, `nav2 status`, `system battery`) answer in about 0.3 s instead of 1-5 s, a closed-loop move starts about 0.15 s after the command, and `track` / `follow` run inside the daemon and start in about 0.6 s instead of 3 s. Halting a daemon-hosted move works from Ctrl-C, `kill`, `estop`, or a lost daemon (the controller's `cmd_vel_timeout` ends it); see `references/RULES-MOTION.md`.

## Obstacle stop

Every base command with a linear velocity checks the whole path it is about to sweep in every LaserScan, point cloud and depth image the profile lists, and watches a running Nav2 collision monitor. It does not start towards an obstacle, stops short of one (a distance move then waits up to 10 s for it to go and carries on; `--wait-clear`, `--clear-for`), and stops when a sensor watching the way is lost (dropped frames get a short grace while another still watches). If the profile knows no range sensor, the move is refused (`--no-obstacle-stop` per command, or `profile set-obstacle --no-sensors` for a robot without any). A single guarded velocity message is zeroed after 0.5 s. "Drive forward until obstacle" is one call. It needs `numpy` (installed with ROS 2). It is not a safety-rated function: it cannot see what no sensor sees, and does not cover turning on the spot or Nav2 goals. See `references/RULES-MOTION.md` Rule 25.

## Following a target

`track` and `follow` are different: `track` finds a visual target (turning on the spot to search) and points the camera at it until it is centred within a tolerance, without driving; `follow` is tracking plus driving until the target is a set safe distance away, then keeping it. `follow` blends forward, strafe and turn into one smooth velocity (through `topics publish-stream`, so the limits, obstacle stop and `estop` apply). Targets: `--color`, `--shape`, `--marker aruco|apriltag`, `--template IMAGE`, or your own `--detector FILE.py:FUNC`. A run stays on the object it first locked onto (three frames in a row, and for a colour target its own shade), so other things of a similar colour do not draw it away. See `references/EXAMPLES.md` and Rule 26 in `references/RULES-MOTION.md`.

## Remote access (MCP, optional)

Claude, Codex or any agent running **on the robot** uses the CLI directly, as above. The `mcp` command group is for clients on **another computer** (a laptop, or a cloud host on the same network): it runs a small [MCP](https://modelcontextprotocol.io) server on the robot that gives the client two tools, `ros2` (run any CLI command, get its JSON) and `estop`. Every call is one CLI process, so the safety policy, motion lock, obstacle stop and watchdog apply as usual. Nothing else in the skill needs the `mcp` package.

Set it up on **any robot** with one command, after the install above (the `mcp` package needs Python 3.11 or newer):

```bash
python3 ~/ros2-skill/scripts/ros2_cli.py mcp setup      # installs the mcp package, starts the server, prints the client command
```

The server listens on every interface (`0.0.0.0`, port 8000), so a client reaches it by the robot's hostname: `claude mcp add --transport http ros2-skill http://<robot>:8000/mcp`. It has **no token by default**: anyone who can reach the port can drive the robot, and plain HTTP is not encrypted. Use it on a network or VPN that only you and your devices can reach, or protect it:

- `mcp token` creates `.mcp/token`; after a restart the server then requires `Authorization: Bearer <token>` (`mcp token --show` prints it). Some clients cannot send a header.
- `--host 127.0.0.1` listens on the robot only; the client opens a tunnel: `ssh -N -L 8000:127.0.0.1:8000 <user>@<robot>`.
- A client that can start a command (such as Pi Roam) can skip the network: `"command": "ssh"`, `"args": ["<robot>", "python3", "<path>/scripts/ros2_cli.py", "mcp", "serve", "--stdio"]`. SSH is the login. `mcp setup` first saves the ROS settings of your shell in `.mcp/env.sh` for it.

`--boot` also starts the server at boot (a systemd user unit, written by `mcp enable`; a copy is in `scripts/systemd/ros2-skill-mcp.service` for a manual install; run `sudo loginctl enable-linger $USER` once to start it without a login). `--host lan` binds the address of the default route only. The single steps are `mcp install`, `mcp start`, `mcp stop`, `mcp status`, `mcp enable`, `mcp disable`, `mcp token` and `mcp serve` (the server in the foreground; `--stdio` for a client that starts the command).

If the robot's agent uses a different checkout of the skill than the one that runs the server, give the server that one with `--cli-path`, so both share one motion lock, profile and safety state.

`mcp install --method` chooses where the package goes; use whichever suits the robot:

| Method | Command it runs | Use when |
|---|---|---|
| `system` (default) | `pip install --break-system-packages` | You want the simplest setup; newer Ubuntu (24.04+) blocks plain `pip install` without this flag |
| `user` | `pip install --user` | You prefer a per-user install and your distro allows it |
| `venv` | a private venv in `.mcp/venv` | You want to keep the system Python clean; `mcp start` uses it automatically (or pass `--python PATH`) |

Safe defaults: the server listens on `127.0.0.1` unless you pass `--host`, any other address needs the token (created for you), and it never starts, stops or reconfigures itself through a client call. Stopping a call (timeout or client cancel) sends the command SIGINT, then SIGTERM, so the move's own halt runs. Limit who may reach the port with a firewall or your VPN rules.

## Layout

| Path | Contents |
|---|---|
| `SKILL.md` | What Claude loads: rules index, hard constraints, core commands |
| `references/` | `RULES-*.md` (conduct, preflight, motion, diagnostics, intent map), `GUIDES.md`, `PROFILE.md`, `EXAMPLES.md`, generated `COMMANDS.md` |
| `scripts/` | `ros2_cli.py` (the only entry point: parser and dispatch), `gen_commands_doc.py` (regenerates `COMMANDS.md`), `discord_tools.py`, and the `ros2skill/` package |
| `scripts/ros2skill/` | `core/` (shared helpers, safety policy, pre-motion check, `snapshot`/`look`, doctor, notes), `ros/` (topics, nodes, services, actions, parameters, controllers, lifecycle, components, packages, bags, logs), `motion/` (motion core, obstacle stop, `plan`), `vision/` (`follow`), `nav/` (Nav2, missions, TF), `profile/` (robot profile, obstacle sensing, capabilities), `process/` (launch, run, Foxglove, ROS daemon, safety watchdog, MCP server), `fastd/` (the fast daemon and the moves it hosts); `paths.py` has every path the skill uses |
| `tests/` | Unit tests, evals (`tests/evals/`), opt-in smoke tests |

Generated at runtime inside the skill directory (gitignored): `.artifacts/` (captures, missions, places), `.presets/` (parameter presets, `safety.json`), `.profiles/` (profiles; a scan that runs in the background leaves `scan.log` there), `.fastd/`, `.mcp/` (MCP token and state).

## Tests

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
python3 -m pytest tests/ -q                      # unit tests; ROS-dependent ones skip without ROS
pytest tests/test_sim_smoke.py --sim             # read-only smoke tests against a running graph (sim:=true or the robot)
ROS2_SIM_MOTION=1 pytest tests/test_sim_smoke.py --sim   # also a 0.1 m closed-loop move and an estop interrupt
tests/sim_ci.sh                                  # launches lekiwi_ros2 sim:=true and runs the smoke tests (CI: .github/workflows/sim.yml; it rewrites the profile, so it refuses on a machine with one unless SIM_CI_FORCE=1)
```

After changing a command's flags, run `python3 scripts/gen_commands_doc.py` (a test fails if `COMMANDS.md` is stale).

## Discord (optional)

`scripts/discord_tools.py send-image` reads a bot token from `--config <path>`, `~/.nanobot/config.json`, or `~/.config/ros2-skill/discord_tools.json`:

```json
{"channels": {"discord": {"token": "YOUR_BOT_TOKEN"}}}
```

## Credits

Adapted from [ros-skill](https://github.com/lpigeon/ros-skill) by [@lpigeon](https://github.com/lpigeon). Apache-2.0.
