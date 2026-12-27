"""Persistent six-box task state; no vehicle or serial control."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import tempfile
import time
import uuid

DEFAULT_PATH = Path(os.environ.get("AGV_SIX_BOX_STATE_PATH", str(Path(__file__).resolve().parents[3] / ".six_box_task_state.json")))
LOCK_PATH = Path(tempfile.gettempdir()) / "agv_six_box_batch.lock"


def read_state(path=DEFAULT_PATH):
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(value, dict) or value.get("busy") not in (0, 1) or type(value.get("busy")) is not int:
            raise ValueError("invalid state")
        if value["busy"] == 1 and not isinstance(value.get("run_id"), str):
            raise ValueError("missing run id")
        return value
    except (OSError, ValueError, TypeError):
        return {"busy": None, "reason": "missing_or_invalid"}


def _write(state, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".six_box_", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(state, stream, ensure_ascii=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(name, path)
        directory = os.open(str(path.parent), os.O_RDONLY)
        try: os.fsync(directory)
        finally: os.close(directory)
    finally:
        if os.path.exists(name): os.unlink(name)


def begin(path=DEFAULT_PATH):
    if read_state(path).get("busy") != 0:
        raise RuntimeError("Task state is not idle; inspect the vehicle and reset manually")
    run_id = uuid.uuid4().hex
    _write({"busy": 1, "run_id": run_id, "reason": "six_box_started", "time": time.time()}, path)
    return run_id


def complete(run_id, path=DEFAULT_PATH):
    current = read_state(path)
    if current.get("busy") != 1 or current.get("run_id") != run_id:
        raise RuntimeError("Task state does not match this run; keeping busy")
    _write({"busy": 0, "run_id": run_id, "reason": "completed_57_stopped", "time": time.time()}, path)


def manual_reset(path=DEFAULT_PATH, lock_path=LOCK_PATH):
    with open(lock_path, "a+") as lock:
        try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc: raise RuntimeError("Six-box task is running; reset refused") from exc
        _write({"busy": 0, "run_id": None, "reason": "manual_reset", "time": time.time()}, path)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Inspect vehicle before first run or after failure")
    parser.add_argument("action", choices=("status", "reset"))
    parser.add_argument("--confirm", action="store_true", help="Confirm that the vehicle has been inspected")
    args = parser.parse_args(argv)
    if args.action == "reset":
        if not args.confirm: parser.error("reset requires --confirm")
        manual_reset()
    print(json.dumps(read_state(), ensure_ascii=False, indent=2))

if __name__ == "__main__": main()
