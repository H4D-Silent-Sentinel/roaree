"""Record sensor traffic and play back its timeline without transmitting packets."""
from __future__ import annotations

import argparse
import json
import threading
import time


class Recording:
    def __init__(self, path, log=print):
        self._file = open(path, "x", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()
        self._log = log

    def write(self, kind, payload, timestamp):
        with self._lock:
            if self._file.closed:
                return
            try:
                row = dict(t=timestamp, kind=kind, payload=payload)
                self._file.write(json.dumps(row, separators=(",", ":")) + "\n")
            except OSError as exc:
                self._file.close()
                self._log(f"recording stopped: {exc}")

    def close(self):
        with self._lock:
            self._file.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    parser.add_argument("--realtime", action="store_true", help="play back at the recorded pace")
    args = parser.parse_args()
    with open(args.recording, encoding="utf-8") as stream:
        rows = sorted((json.loads(line) for line in stream), key=lambda row: row["t"])
    if not rows:
        return
    start = time.monotonic()
    for row in rows:
        elapsed = row["t"] - rows[0]["t"]
        if args.realtime:
            time.sleep(max(0, start + elapsed - time.monotonic()))
        print(f"{elapsed:8.3f}s  {row['kind']:8}  {json.dumps(row['payload'])}", flush=True)


if __name__ == "__main__":
    main()
