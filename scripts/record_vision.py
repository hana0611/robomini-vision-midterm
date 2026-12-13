"""Record the actual vision display frames, alongside the independent score log."""

import csv
import os
import sys
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
FPS = 12
WIDTH, HEIGHT = 960, 648


class Recorder:
    def __init__(self, run_dir):
        self.next_stamp = None
        self.last_stamp = None
        self.score_path = run_dir / "score/score.csv"
        self.last_frame = np.zeros((540, 960, 3), dtype=np.uint8)
        cv2.putText(self.last_frame, "Waiting for the simulated camera", (40, 250),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (235, 240, 255), 2)
        self.writer = cv2.VideoWriter(
            str(run_dir / "reproduction.avi"), cv2.VideoWriter_fourcc(*"MJPG"),
            FPS, (WIDTH, HEIGHT),
        )
        if not self.writer.isOpened():
            raise RuntimeError("Failed to open the video writer")
        self.write()

    def write(self):
        try:
            with self.score_path.open(newline="") as stream:
                rows = [row for row in csv.DictReader(stream) if None not in row.values()]
            score = rows[-1] if rows else None
        except FileNotFoundError:
            score = None
        frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        frame[:540] = self.last_frame
        lines = ["NOVA | Gazebo | 12 fps playback | sampled frames"]
        if self.last_stamp is not None:
            lines[0] += f" | Image {self.last_stamp:.3f}s"
        if score:
            stage_keys = ("fixed_hits", "random_fixed_hits", "small_hits", "big_hits")
            hits = [int(score[key]) for key in stage_keys]
            complete = sum(hit >= 5 for hit in hits)
            lines.append(
                f"FIXED {hits[0]}   RANDOM {hits[1]}   SMALL {hits[2]}   BIG {hits[3]}"
                f"   |   Complete: {complete}/4"
            )
            lines.append(
                f"Score update {float(score['sim_s']):.2f}s"
                f"   |   Shots {score['shots']}   Score {score['sim_score']}   Penalty {score['penalty']}"
            )
        else:
            lines.append("Waiting for /score")
        for index, line in enumerate(lines):
            color = (144, 224, 202) if index == 1 else (235, 240, 255)
            cv2.putText(frame, line, (19, 567 + index * 30), cv2.FONT_HERSHEY_SIMPLEX, 0.66, color, 1, cv2.LINE_AA)
        self.writer.write(frame)

    def show(self, stamp, image):
        # Sample by simulator time. Never encode long batches of duplicates in the ROS callback.
        if self.next_stamp is not None and stamp < self.next_stamp:
            return
        self.next_stamp = stamp + 1 / FPS
        self.last_stamp = stamp
        self.last_frame = cv2.resize(image, (960, 540), interpolation=cv2.INTER_AREA)
        self.write()

    def close(self):
        # Keep the final scoreboard readable even when the last message came after the last image.
        for _ in range(2 * FPS):
            self.write()
        self.writer.release()


def main():
    cv2.setNumThreads(1)
    sys.path.insert(0, str(ROOT / "代码"))
    import vision_node

    recorder = Recorder(Path(os.environ["NOVA_RUN_DIR"]))
    try:
        vision_node.main(frame_sink=recorder.show)
    finally:
        recorder.close()


if __name__ == "__main__":
    main()
