"""Every XLeRobot teleop/debug run gets its own folder, so nothing is overwritten and runs can be
compared later.

    <lerobot checkout>/debug_logs/<YYYYmmdd_HHMMSS>_<script>/     (XLEROBOT_DEBUG_DIR overrides the root)
        console.txt   everything printed: stdout + stderr, warnings, the crash traceback
        meta.json     command line, XLEROBOT_* env vars, start/end time, outcome, note
        ...           tool files (power.csv, events.csv, ...)
    debug_logs/index.tsv   one line per finished run: start, script, outcome, folder, command, note

Started automatically by both XLeRobot robot classes and the debug scripts; one session per process.
XLEROBOT_NOTE="what I changed" adds a note to any run.
"""

import atexit
import json
import logging
import os
import sys
from datetime import datetime
from pathlib import Path

_ROOT_DEFAULT = Path(__file__).resolve().parents[4] / "debug_logs"
_session: "Session | None" = None


def root() -> Path:
    return Path(os.environ.get("XLEROBOT_DEBUG_DIR") or _ROOT_DEFAULT)


class _Tee:
    def __init__(self, stream, f):
        self._stream, self._f = stream, f

    def write(self, s):
        n = self._stream.write(s)
        try:
            self._f.write(s.replace("\a", ""))
            self._f.flush()
        except ValueError:  # file closed at interpreter exit
            pass
        return n

    def flush(self):
        self._stream.flush()

    def __getattr__(self, name):  # isatty, fileno, encoding, ...
        return getattr(self._stream, name)


class Session:
    def __init__(self, tool: str, note: str = ""):
        self.start = datetime.now()
        self.tool = tool
        self.note = note or os.environ.get("XLEROBOT_NOTE", "")
        self.outcome = "ok"
        self.dir = root() / f"{self.start:%Y%m%d_%H%M%S}_{tool}"
        self.dir.mkdir(parents=True, exist_ok=True)
        self._f = open(self.dir / "console.txt", "a")
        orig_out, orig_err = sys.stdout, sys.stderr
        sys.stdout, sys.stderr = _Tee(orig_out, self._f), _Tee(orig_err, self._f)
        # logging handlers created before us still point at the original stderr
        for h in logging.getLogger().handlers:
            if isinstance(h, logging.StreamHandler) and h.stream in (orig_err, orig_out):
                h.stream = sys.stderr if h.stream is orig_err else sys.stdout
        prev_hook = sys.excepthook

        def hook(t, v, tb):
            self.outcome = "interrupted" if t is KeyboardInterrupt else f"crashed: {t.__name__}: {str(v)[:160]}"
            prev_hook(t, v, tb)

        sys.excepthook = hook
        self._write_meta()
        atexit.register(self._finish)

    def _write_meta(self, end=None):
        env = {k: v for k, v in os.environ.items() if k.startswith("XLEROBOT_")}
        meta = {"tool": self.tool, "argv": sys.argv, "cwd": os.getcwd(), "env": env, "note": self.note,
                "start": self.start.isoformat(timespec="seconds"),
                "end": end.isoformat(timespec="seconds") if end else None, "outcome": self.outcome}
        (self.dir / "meta.json").write_text(json.dumps(meta, indent=1))

    def _finish(self):
        end = datetime.now()
        self._write_meta(end)
        line = "\t".join([f"{self.start:%Y-%m-%d %H:%M:%S}", self.tool, self.outcome.replace("\t", " "),
                          self.dir.name, " ".join(sys.argv).replace("\t", " "), self.note.replace("\n", " ")])
        try:
            idx = root() / "index.tsv"
            new = not idx.exists()
            with open(idx, "a") as f:
                if new:
                    f.write("start\ttool\toutcome\tfolder\tcommand\tnote\n")
                f.write(line + "\n")
        except OSError:
            pass
        sys.__stdout__.write(f"[debug log] run saved in {self.dir}\n")
        try:
            self._f.close()
        except Exception:
            pass

    def file(self, name: str) -> Path:
        return self.dir / name


def start_session(tool: str | None = None, note: str = "") -> Session:
    """The process's run folder, created on first call (later calls return the same one)."""
    global _session
    if _session is None:
        _session = Session(tool or Path(sys.argv[0]).stem or "python", note)
    elif note and not _session.note:
        _session.note = note
    return _session
