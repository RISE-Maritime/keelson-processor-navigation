"""conduct.state_file: the conduct record kept across a restart, on disk.

The only I/O behind ``conduct.on_restart``; the record itself is ``nav.conduct.persist``. A write
goes to a sibling temporary file and is renamed over the old one, so a process killed mid-write
leaves the previous record, never half of one.
"""

from __future__ import annotations

import json
import logging
import os
from pathlib import Path

logger = logging.getLogger(__name__)


class StateFile:
    def __init__(self, path: str):
        self.path = Path(path)

    def load(self) -> dict | None:
        """The last record written, or None: none yet, or one that cannot be read (logged)."""
        try:
            return json.loads(self.path.read_text())
        except FileNotFoundError:
            return None
        except (OSError, ValueError):
            logger.warning("conduct state %s cannot be read; starting without it", self.path)
            return None

    def save(self, doc: dict) -> None:
        tmp = self.path.with_suffix(self.path.suffix + ".tmp")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(doc))
            os.replace(tmp, self.path)
        except OSError:
            logger.exception("conduct state %s could not be written", self.path)
