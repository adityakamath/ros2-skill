"""Automatic configuration notes and pruning."""

import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from ros2skill.core import memory  # noqa: E402


class TestNotes(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        for patch in (mock.patch.object(memory, "NOTES_STORE", Path(self.tmp.name) / "notes.json"),
                      mock.patch.dict(os.environ, {"ROS2_SKILL_NO_AUTONOTES": ""})):
            patch.start()
            self.addCleanup(patch.stop)

    def _config(self, i, package="p", launch="a.launch.py", now="2026-01-01T00:00:00"):
        return memory.remember_configuration("launch", package, launch, [f"x:={i}"], now=now)

    def test_new_configuration_is_noted_once(self):
        self.assertIsNotNone(self._config(1))
        self.assertIsNone(self._config(1))
        self.assertEqual([n["uses"] for n in memory.recall()], [2])

    def test_secret_is_not_stored(self):
        note = memory.remember_configuration("run", "p", "e", ["api_key:=abc123", "use_sim_time:=true"])
        self.assertNotIn("abc123", note["text"])
        self.assertIn("use_sim_time:=true", note["text"])

    def test_per_target_limit_drops_least_recently_used(self):
        for i in range(memory.MAX_PER_TARGET + 2):
            self._config(i, now=f"2026-01-01T00:00:{i:02d}")
        texts = [n["text"] for n in memory.recall()]
        self.assertEqual(len(texts), memory.MAX_PER_TARGET)
        self.assertNotIn("launch new p a.launch.py x:=0", texts)

    def test_total_limit_keeps_the_users_notes(self):
        memory.remember("the dock is by the door", now="2026-01-01T00:00:00")
        for i in range(memory.MAX_NOTES + 5):
            self._config(i, package=f"p{i}", now=f"2026-01-02T00:00:{i:02d}")
        notes = memory.recall(limit=200)
        self.assertEqual(len(notes), memory.MAX_NOTES)
        self.assertIn("the dock is by the door", [n["text"] for n in notes])

    def test_old_and_duplicate_notes_are_pruned(self):
        memory.remember("same  fact", now="2025-01-01T00:00:00")
        memory.remember("Same fact", now="2025-01-02T00:00:00")
        self._config(1, now="2025-01-01T00:00:00")
        memory.prune(now="2026-01-01T00:00:00")
        self.assertEqual([n["text"] for n in memory.recall()], ["Same fact"])

    def test_context_is_bounded(self):
        for i in range(10):
            memory.remember(f"{i} " + "y" * 900)
        self.assertLess(sum(map(len, memory.context_notes())), memory.MAX_CONTEXT_CHARS + 100)


if __name__ == "__main__":
    unittest.main()
