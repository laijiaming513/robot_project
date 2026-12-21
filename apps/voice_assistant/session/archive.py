"""Persist final transcripts and completed replies in a local SQLite file."""

from contextlib import contextmanager
import os
from pathlib import Path
import sqlite3

from session.memory import init_memory


DEFAULT_DB = Path.home() / ".local" / "state" / "robot_project" / "voice_chat.sqlite3"


@contextmanager
def open_archive(path):
    path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    try:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except FileExistsError:
        pass
    else:
        os.close(fd)
    db = sqlite3.connect(path)
    try:
        db.execute("""
            CREATE TABLE IF NOT EXISTS turns (
                id INTEGER PRIMARY KEY,
                session_id TEXT NOT NULL,
                created_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
                transcript TEXT NOT NULL,
                reply TEXT,
                completed_at TEXT
            )
        """)
        db.execute("CREATE INDEX IF NOT EXISTS turns_session ON turns(session_id, id)")
        init_memory(db)
        db.commit()
        yield db
    finally:
        db.close()


def record_question(db, session_id, transcript):
    with db:
        return db.execute(
            "INSERT INTO turns(session_id, transcript) VALUES (?, ?)", (session_id, transcript),
        ).lastrowid


def finish_turn(db, turn_id, reply):
    with db:
        db.execute("UPDATE turns SET reply=?, completed_at=CURRENT_TIMESTAMP WHERE id=?",
                   (reply, turn_id))
