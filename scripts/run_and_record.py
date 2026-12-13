"""Run NOVA, capturing its frame output without a desktop session."""

import csv
import json
import os
import signal
import subprocess
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def read_rows(path):
    if not path.is_file():
        return []
    with path.open(newline="") as stream:
        return [row for row in csv.DictReader(stream) if None not in row.values()]


def wait_for(check, process, deadline, label):
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"{label}: process stopped with exit code {process.returncode}")
        result = check()
        if result:
            return result
        time.sleep(2)
    raise TimeoutError(f"{label}: no result within time limit")


def stop_group(process):
    for sig, seconds in [(signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 3)]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.poll()
            return
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.2)


def run():
    subprocess.run(["bash", "scripts/03_new_run.sh"], cwd=ROOT, check=True)
    run_dir = Path((ROOT / "复现结果/当前轮次.txt").read_text().strip())
    state = {"status": "started"}
    processes = []
    env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1")
    env.setdefault("LP_NUM_THREADS", "3")
    env.setdefault("OPENBLAS_NUM_THREADS", "1")
    state["render_threads"] = env["LP_NUM_THREADS"]
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)

    def start(name, *args):
        with (run_dir / (name + ".stdout")).open("wb") as stream:
            p = subprocess.Popen(
                args, cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append(p)
        return p

    try:
        sim = start("sim_launch", "bash", "scripts/04_sim.sh")
        time.sleep(3)
        if sim.poll() is not None:
            raise RuntimeError("Simulation launch stopped")
        score = start("score_launch", "bash", "scripts/05_observe.sh")
        score_path = run_dir / "score/score.csv"
        first = wait_for(lambda: read_rows(score_path), score, time.monotonic() + 150, "Initial scoreboard")[0]
        hit_fields = ("fixed_hits", "random_fixed_hits", "small_hits", "big_hits")
        if int(first["shots"]) != 0 or any(int(first[key]) for key in hit_fields):
            raise RuntimeError(f"Scoreboard was not at zero at start: {first}")
        print("NOVA_SCORE_ZERO confirmed", flush=True)
        vision = start(
            "vision_launch", "bash", "-c",
            'source scripts/env.sh && exec /usr/bin/python3 scripts/record_vision.py '
            '--fire --output "$NOVA_RUN_DIR/vision" --ros-args -p use_sim_time:=true',
        )
        vision_path = run_dir / "vision/vision.csv"
        wait_for(lambda: read_rows(vision_path), vision, time.monotonic() + 180, "Vision output")
        print("NOVA_VISION_ROWS confirmed", flush=True)
        until = time.monotonic() + 900
        previous = None
        while time.monotonic() < until:
            if any(p.poll() is not None for p in processes):
                raise RuntimeError("A simulation, vision, or scoreboard process stopped")
            last = read_rows(score_path)[-1]
            counts = tuple(int(last[key]) for key in hit_fields)
            if counts != previous:
                print(f"NOVA_HITS {counts} shots={last['shots']} sim_s={last['sim_s']}", flush=True)
                previous = counts
            if all(n >= 5 for n in counts):
                state["status"] = "all_four_complete"
                break
            time.sleep(2)
        else:
            state["status"] = "time_limit"
    except (RuntimeError, TimeoutError) as exc:
        state.update(status="incomplete", error=str(exc))
        print(f"NOVA_INCOMPLETE {exc}", flush=True)
    except KeyboardInterrupt:
        state["status"] = "interrupted"
    finally:
        for process in reversed(processes):
            stop_group(process)
        rows = read_rows(run_dir / "score/score.csv")
        vision_rows = read_rows(run_dir / "vision/vision.csv")
        state["score_last"] = rows[-1] if rows else None
        state["vision_rows"] = len(vision_rows)
        (run_dir / "vm_summary.json").write_text(json.dumps(state, indent=2) + "\n")
        print(json.dumps(state), flush=True)
    return state["status"] == "all_four_complete"


if __name__ == "__main__":
    raise SystemExit(0 if run() else 1)
