"""Show annotated camera frames in a separate OpenCV window."""

from collections import deque
from pathlib import Path
from queue import Empty, Full, Queue
import struct
import subprocess
import sys
from threading import Event, Thread

import cv2
import numpy as np


# A four-byte length tells the viewer where each JPEG ends in the pipe.
FRAME_LENGTH = struct.Struct("!I")
WINDOW_NAME = "robot camera 1"


class CameraPreview:
    """Send frames to the viewer without doing pipe I/O in the robot loop."""

    def __init__(self):
        self.frames = Queue(maxsize=1)
        self.stopping = Event()
        self.process = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve())],
            stdin=subprocess.PIPE,
        )
        self.writer = Thread(target=self._send_frames, daemon=True)
        self.writer.start()

    def submit(self, frame):
        if self.stopping.is_set() or self.process.poll() is not None:
            return
        try:
            self.frames.put_nowait(frame)
        except Full:
            # A slow viewer can skip frames; it must not slow down the robot.
            pass

    def _send_frames(self):
        try:
            with self.process.stdin as pipe:
                while not self.stopping.is_set():
                    try:
                        frame = self.frames.get(timeout=0.1)
                    except Empty:
                        continue
                    ok, jpeg = cv2.imencode(".jpg", frame)
                    if ok:
                        data = jpeg.tobytes()
                        pipe.write(FRAME_LENGTH.pack(len(data)))
                        pipe.write(data)
                        pipe.flush()
        except (OSError, cv2.error) as error:
            if not isinstance(error, BrokenPipeError):
                print(f"Camera preview stopped: {error}")
        finally:
            self.stopping.set()

    def close(self):
        self.stopping.set()
        try:
            self.process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.writer.join(timeout=1)


def _read_bytes(pipe, size):
    data = bytearray()
    while len(data) < size:
        chunk = pipe.read(size - len(data))
        if not chunk:
            break
        data.extend(chunk)
    return data


def _receive_frames(pipe, frames, finished):
    try:
        while True:
            header = _read_bytes(pipe, FRAME_LENGTH.size)
            if len(header) != FRAME_LENGTH.size:
                break
            (size,) = FRAME_LENGTH.unpack(header)
            data = _read_bytes(pipe, size)
            if len(data) != size:
                break
            frame = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                frames.append(frame)
    finally:
        finished.set()


def main():
    """Run all window operations on this process's main thread."""
    frames = deque(maxlen=1)
    finished = Event()
    try:
        cv2.namedWindow(WINDOW_NAME)
        waiting = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.putText(waiting, "Waiting for camera...", (20, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imshow(WINDOW_NAME, waiting)
        # Use an unbuffered pipe so closing the window can exit even when
        # the reader thread is waiting for a frame.
        pipe = open(sys.stdin.fileno(), "rb", buffering=0, closefd=False)
        Thread(target=_receive_frames, args=(pipe, frames, finished),
               daemon=True).start()

        while not finished.is_set() or frames:
            if frames:
                cv2.imshow(WINDOW_NAME, frames.pop())
            key = cv2.waitKey(20) & 0xFF
            if key in (27, ord("q")):
                break
            if cv2.currentUIFramework() != "WAYLAND":
                if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except cv2.error as error:
        print(f"Camera preview unavailable: {error}")


if __name__ == "__main__":
    main()
