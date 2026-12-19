#!/usr/bin/env python3
"""Robot memory that outlives the session, readable without rclpy: named places (``nav2 place``, read by ``plan``) and
free-form notes (``notes remember|recall|forget``). Both live in ``.artifacts/`` next to each other and outside every
profile, so a profile switch or rescan never touches them."""

import contextlib
import fcntl
import json
import os
import pathlib
import re
import time
from pathlib import Path
from ros2skill.paths import ARTIFACTS_DIR

# Named places on disk, readable without importing rclpy (``plan`` compiles goals with them).
PLACE_DIR = ARTIFACTS_DIR / "places"


def list_places(place_dir=None):
    place_dir = place_dir or PLACE_DIR
    if not place_dir.exists():
        return []
    places = []
    for path in sorted(place_dir.glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            continue
        if isinstance(data, dict) and data.get("name"):
            places.append(data)
    return places


# ---------------------------------------------------------------------------
# Notes
# ---------------------------------------------------------------------------

# ``notes``: free-form robot memory that outlives the session (dock pose, map update dates, quirks).
# 
# Stored in ``.artifacts/notes.json`` next to the named places; the file is not part of any profile, so it
# survives profile switches and rescans. ``recall`` matches every query word, case-insensitively.

NOTES_STORE = ARTIFACTS_DIR / "notes.json"


def _read():
    try:
        data = json.loads(NOTES_STORE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"next_id": 1, "notes": []}
    notes = [n for n in data.get("notes", []) if isinstance(n, dict) and "id" in n and "text" in n] if isinstance(data, dict) else []
    floor = max((n["id"] for n in notes), default=0) + 1
    return {"next_id": max(floor, data.get("next_id", 1)) if isinstance(data, dict) else floor, "notes": notes}


def _load():
    return _read()["notes"]


def _save(state):
    NOTES_STORE.parent.mkdir(parents=True, exist_ok=True)
    tmp = NOTES_STORE.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, NOTES_STORE)


# Limits that keep the notes small. Only automatic notes are ever removed by pruning.
MAX_NOTES = 30          # total notes before the least recently used automatic ones go
MAX_PER_TARGET = 5      # automatic configurations kept for one launch file or executable
MAX_AGE_DAYS = 90       # an automatic note unused for this long goes
MAX_CONTEXT_CHARS = 3000   # of the notes loaded with the skill
_STAMP = "%Y-%m-%dT%H:%M:%S"
_SECRET = re.compile(r"(?i)^([^:=]*(?:key|token|passw|secret|credential)[^:=]*)(:=|=)(.+)$")


@contextlib.contextmanager
def _locked():
    """Two sessions can write notes at the same time."""
    NOTES_STORE.parent.mkdir(parents=True, exist_ok=True)
    with open(NOTES_STORE.with_suffix(".lock"), "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def _used(note):
    return note.get("last_used") or note.get("created_at") or ""


def _pruned(notes, now):
    """Return ``(kept, removed)``; *removed* holds ``{"id", "reason", "text"}``."""
    removed, gone = [], set()

    def drop(note, reason):
        gone.add(note["id"])
        removed.append({"id": note["id"], "reason": reason, "text": note["text"]})

    seen = set()
    for note in sorted(notes, key=lambda n: (n.get("source") != "auto", _used(n), n["id"]), reverse=True):
        same = " ".join(note["text"].lower().split())
        if same in seen:
            drop(note, "duplicate")
        seen.add(same)

    limit = time.strftime(_STAMP, time.localtime(time.mktime(time.strptime(now, _STAMP)) - MAX_AGE_DAYS * 86400))
    auto = sorted((n for n in notes if n.get("source") == "auto" and n["id"] not in gone),
                  key=lambda n: (_used(n), n["id"]), reverse=True)
    per_target = {}
    for note in auto:
        target = note.get("target")
        per_target[target] = per_target.get(target, 0) + 1
        if _used(note) < limit:
            drop(note, f"unused for {MAX_AGE_DAYS} days")
        elif per_target[target] > MAX_PER_TARGET:
            drop(note, f"more than {MAX_PER_TARGET} configurations of {target}")
    for note in reversed(auto):
        if len(notes) - len(gone) <= MAX_NOTES:
            break
        if note["id"] not in gone:
            drop(note, f"more than {MAX_NOTES} notes")
    return [n for n in notes if n["id"] not in gone], removed


def prune(dry_run=False, now=None):
    """Remove duplicate and old automatic notes. A note a person wrote goes only when it is a duplicate."""
    with _locked():
        state = _read()
        kept, removed = _pruned(state["notes"], now or time.strftime(_STAMP))
        if removed and not dry_run:
            _save({"next_id": state["next_id"], "notes": kept})
    return removed


def remember(text, tags=None, now=None):
    """Append a note; ids only grow, so a forgotten id is never reused. Returns the stored note."""
    now = now or time.strftime(_STAMP)
    with _locked():
        state = _read()
        note = {"id": state["next_id"], "text": text.strip(),
                "tags": sorted({t.strip().lower() for t in (tags or []) if t.strip()}),
                "created_at": now}
        kept, _removed = _pruned(state["notes"] + [note], now)
        _save({"next_id": note["id"] + 1, "notes": kept})
    return note


def redact(words):
    """Never store a secret given as ``name:=value``."""
    return [_SECRET.sub(r"\1\2<redacted>", str(w)) for w in words]


def remember_configuration(kind, package, name, args=(), env_file=None, now=None):
    """Note a launch file or executable start that is not known yet; a known one is only marked as used.

    Returns the new note, or None when the configuration was already there."""
    if os.environ.get("ROS2_SKILL_NO_AUTONOTES"):
        return None
    now = now or time.strftime(_STAMP)
    args = redact(args or [])
    target = f"{package} {name}"
    text = " ".join([f"{kind} new {target}", *args]) + (f" --env-file {env_file}" if env_file else "")
    with _locked():
        state = _read()
        notes, next_id = state["notes"], state["next_id"]
        known = next((n for n in notes if n.get("source") == "auto" and n["text"] == text), None)
        if known:
            known["last_used"] = now
            known["uses"] = known.get("uses", 1) + 1
            note = None
        else:
            note = {"id": next_id, "text": text, "tags": ["config"], "source": "auto", "target": target,
                    "created_at": now, "last_used": now, "uses": 1}
            notes, next_id = notes + [note], next_id + 1
        kept, _removed = _pruned(notes, now)
        _save({"next_id": next_id, "notes": kept})
    return note


def context_notes():
    """The notes loaded with the skill: most recently used first, bounded in size."""
    out, size = [], 0
    for note in sorted(_load(), key=lambda n: (_used(n), n["id"]), reverse=True):
        line = f"#{note['id']} {note['text']}"
        size += len(line)
        if size > MAX_CONTEXT_CHARS:
            out.append("more notes: run `notes recall`")
            break
        out.append(line)
    return out


def recall(query="", tag=None, limit=20):
    """Newest first; every word of *query* must appear in the text or a tag."""
    words = [w.lower() for w in (query or "").split()]
    out = []
    for note in reversed(_load()):
        haystack = (note["text"] + " " + " ".join(note.get("tags", []))).lower()
        if tag and tag.lower() not in note.get("tags", []):
            continue
        if all(w in haystack for w in words):
            out.append(note)
    return out[:limit]


def forget(note_id):
    with _locked():
        state = _read()
        kept = [n for n in state["notes"] if n["id"] != note_id]
        if len(kept) == len(state["notes"]):
            return False
        _save({"next_id": state["next_id"], "notes": kept})
    return True


def cmd_notes(args):
    from ros2skill.core.utils import output
    sub = args.subcommand
    if sub == "remember":
        text = " ".join(args.text).strip()
        if not text:
            return output({"error": "nothing to remember: give the note text"})
        return output({"saved": True, "note": remember(text, args.tag)})
    if sub == "recall":
        found = recall(" ".join(args.query), args.tag, args.limit)
        return output({"notes": found, "count": len(found), "store": str(NOTES_STORE)})
    if sub == "prune":
        removed = prune(dry_run=args.dry_run)
        return output({"removed": removed, "count": len(removed), "dry_run": args.dry_run})
    if not forget(args.id):
        return output({"error": f"no note with id {args.id}"})
    output({"forgotten": True, "id": args.id})
