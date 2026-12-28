#!/usr/bin/env python3
"""Doc drift guards: generated COMMANDS.md is current, documented commands exist, links resolve."""

import os
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

try:
    import argparse
    from ros2_cli import build_parser
    import gen_commands_doc
    _IMPORT_ERROR = None
except Exception as exc:  # no ROS 2 environment
    _IMPORT_ERROR = exc

DOCS = [ROOT / "SKILL.md", ROOT / "README.md", *sorted((ROOT / "references").glob("*.md"))]


def _tree(parser):
    """{command: {subcommand, ...}} for the first two levels of the argparse tree."""
    out = {}
    for action in parser._actions:
        if isinstance(action, argparse._SubParsersAction):
            for name, sub in action.choices.items():
                subs = set()
                for a in sub._actions:
                    if isinstance(a, argparse._SubParsersAction):
                        subs |= set(a.choices)
                out[name] = subs
    return out


@unittest.skipIf(_IMPORT_ERROR, f"ros2_cli not importable: {_IMPORT_ERROR}")
class TestDocs(unittest.TestCase):
    @unittest.skipUnless((3, 10) <= sys.version_info[:2] < (3, 13),
                         "argparse help text differs before 3.10 (\"optional arguments:\") and from 3.13 (one \"-n, --max-msgs\" "
                         "metavar); the file is generated on 3.10 to 3.12 (the robots run 3.12)")
    def test_commands_md_is_current(self):
        current = (ROOT / "references" / "COMMANDS.md").read_text(encoding="utf-8")
        self.assertEqual(current, gen_commands_doc.render(),
                         "references/COMMANDS.md is stale: run scripts/gen_commands_doc.py")

    def test_documented_commands_exist(self):
        tree = _tree(build_parser())
        bad = []
        for doc in DOCS:
            if doc.name in ("COMMANDS.md",):
                continue
            for lineno, line in enumerate(doc.read_text(encoding="utf-8").splitlines(), 1):
                for m in re.finditer(r"(?:python3\s+\S*ros2_cli\.py|(?:^|[`;(]\s*)CLI)\s+([a-z0-9-]+)(?:\s+([a-z][a-z0-9-]*))?", line):
                    cmd, sub = m.groups()
                    if cmd.startswith("-"):  # global options such as --timeout
                        continue
                    if cmd not in tree:
                        bad.append(f"{doc.name}:{lineno}: unknown command '{cmd}'")
                    elif sub and tree[cmd] and sub not in tree[cmd] and re.fullmatch(r"[a-z-]+", sub):
                        # a lowercase word after a command with subcommands must be one of them
                        if not any(sub == w for w in ("to", "and", "or", "is", "for", "the", "with", "in", "on", "that")):
                            bad.append(f"{doc.name}:{lineno}: '{cmd} {sub}' is not a subcommand")
        self.assertEqual(bad, [])

    def test_every_parser_subcommand_has_a_handler(self):
        """A subcommand that parses but has no DISPATCH entry just prints help (nav2 mission/place did)."""
        import ros2_cli
        missing = []
        for cmd, subs in _tree(build_parser()).items():
            for sub in (subs or {None}):
                if (cmd, sub) not in ros2_cli.DISPATCH:
                    missing.append((cmd, sub))
        self.assertEqual(missing, [])

    def test_relative_links_resolve(self):
        bad = []
        for doc in DOCS:
            for link in re.findall(r"\]\(([^)#]+)(?:#[^)]*)?\)", doc.read_text(encoding="utf-8")):
                if not link.startswith(("http", "mailto")) and not (doc.parent / link).exists():
                    bad.append(f"{doc.name}: {link}")
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()


@unittest.skipIf(_IMPORT_ERROR, f"ros2_cli not importable: {_IMPORT_ERROR}")
class TestHardConstraintReferences(unittest.TestCase):
    """Rule files point at "SKILL.md hard constraint N" in prose: keep N real and pointing at the right rule."""

    def test_references_resolve_to_the_numbered_constraint(self):
        import re
        skill = (ROOT / "SKILL.md").read_text(encoding="utf-8")
        section = skill.split("## Hard constraints", 1)[1].split("\n## ", 1)[0]
        items = {int(m.group(1)): m.group(2) for m in re.finditer(r"^(\d+)\. (.*)$", section, re.M)}
        self.assertIn(1, items)
        self.assertIn("The skill starts and stops the robot stack", items[1])
        for command in ("nodes kill", "launch new", "run new", "component standalone", "foxglove"):
            self.assertIn(command, items[1], f"hard constraint 1 must list `{command}`")
        for doc in DOCS:
            for number in re.findall(r"hard constraint (\d+)", doc.read_text(encoding="utf-8"), re.I):
                self.assertIn(int(number), items, f"{doc.name} cites hard constraint {number}, which SKILL.md does not have")
                if doc.name != "SKILL.md" and int(number) == 1:
                    self.assertIn("The skill starts and stops the robot stack", items[1])


class TestEntryPointsHaveHelp(unittest.TestCase):
    """Every module the skill launches as ``python3 -m`` or by path answers --help without doing its job."""

    def test_help_exits_cleanly_and_starts_nothing(self):
        import subprocess
        import sys
        scripts = ROOT / "scripts"
        env = dict(__import__("os").environ, PYTHONPATH=str(scripts))
        for argv in (["-m", "ros2skill.fastd.daemon"], ["-m", "ros2skill.nav.mission"], ["-m", "ros2skill.process.watchdog"],
                     ["-m", "ros2skill.profile.capabilities"], [str(scripts / "gen_commands_doc.py")],
                     [str(scripts / "discord_tools.py")], [str(scripts / "ros2_cli.py")]):
            out = subprocess.run([sys.executable, *argv, "--help"], capture_output=True, text=True, timeout=20, env=env)
            self.assertEqual(out.returncode, 0, (argv, out.stderr[-300:]))
            self.assertIn("usage", out.stdout.lower(), argv)


class TestRenameLeftNothingBehind(unittest.TestCase):
    """The module rename must not have touched strings that only look like module names."""

    def test_no_xml_tag_or_file_name_was_rewritten_into_a_module_path(self):
        import re
        offenders = []
        for path in (ROOT / "scripts").rglob("*.py"):
            for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
                if re.search(r"""iter\(["']ros2skill|join\([^)]*["']ros2skill/""", line):
                    offenders.append(f"{path.name}:{n}")
        self.assertEqual(offenders, [])
