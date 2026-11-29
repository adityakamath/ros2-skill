"""Where the skill lives and what it writes: one definition for every module."""

import os
import sys
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
SCRIPTS_DIR = PACKAGE_DIR.parent
SKILL_ROOT = SCRIPTS_DIR.parent
CLI_PATH = SCRIPTS_DIR / "ros2_cli.py"
ARTIFACTS_DIR = SKILL_ROOT / ".artifacts"
PRESETS_DIR = SKILL_ROOT / ".presets"
PROFILES_DIR = SKILL_ROOT / ".profiles"
FASTD_DIR = SKILL_ROOT / ".fastd"
LAUNCH_SCRIPTS_DIR = SKILL_ROOT / ".launch_scripts"


def module_command(module):
    """argv that runs *module* (e.g. ``ros2skill.nav.mission``) as ``python3 -m``; pair with :func:`module_env`."""
    return [sys.executable, "-m", module]


def module_env(env=None):
    """*env* (default: the current one) with the scripts directory on PYTHONPATH, so ``-m ros2skill...`` resolves."""
    env = dict(os.environ if env is None else env)
    env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(SCRIPTS_DIR), env.get("PYTHONPATH")]))
    return env
