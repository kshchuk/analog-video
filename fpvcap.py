"""fpvcap: frames from the ARKMICRO analog FPV receiver for a real-time CV pipeline.

Two sources:
  UvcgrabSource       our libusb driver (uvcgrab): lowest latency, capture timestamps, needs sudo
  AVFoundationSource  OpenCV on the normal macOS camera driver: no sudo, no capture timestamps

    from fpvcap import open_receiver
    with open_receiver() as cap:        # = frame_index="640x480", color="bgr"
        for f in cap.frames(latest=True):
            process(f.image)
            print(f.age() * 1000)       # ms since this frame's first USB packet arrived

latest=True keeps only the newest frame: when processing is slower than the receiver's ~49 fps, older frames
are skipped (counted in Frame.skipped) instead of queueing up. Skipped frames are never decoded.

color: "bgr" (h x w x 3, OpenCV's order), "rgb" (h x w x 3, for models that expect RGB), "gray" (h x w; for
YUY2 a zero-cost view of the Y plane), or "raw" (the payload as received: YUY2 h x w x 2, or the JPEG bytes).
Colour costs next to nothing: YUY2 -> BGR/RGB ~0.03 ms at 352x288, a 640x480 JPEG ~0.1 ms more than gray.

size=(w, h): scale every frame to this size, so the pipeline sees the same geometry whichever firmware mode the
receiver came up in (640x480 exists complete only in MJPEG mode, YUY2 mode gives 352x288). Frame.native says
what the receiver actually sent. Vertical detail is one PAL field (~288 lines) in every mode anyway.
"""
from __future__ import annotations

import ctypes
import os
import struct
import subprocess
import threading
import time
from dataclasses import dataclass
from typing import BinaryIO, Iterator

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
UVCGRAB = os.path.join(HERE, "uvcgrab")
HEADER = struct.Struct("<4sIHH4sdd")  # must match HDR=1 in uvcgrab.c

_libc = ctypes.CDLL(None)
_QOS_CLASS_USER_INTERACTIVE = 0x21


def realtime_thread() -> None:
    """Ask macOS to run the calling thread like a UI thread: performance cores, least scheduling delay.
    Worth calling from the thread that runs the CV pipeline too."""
    _libc.pthread_set_qos_class_self_np(_QOS_CLASS_USER_INTERACTIVE, 0)


def now() -> float:
    """Clock of the capture timestamps (mach_absolute_time), in seconds."""
    return time.clock_gettime(time.CLOCK_UPTIME_RAW)


@dataclass
class Frame:
    image: np.ndarray        # see color
    seq: int                 # frame number since the source started
    t_received: float        # now() when the frame had been read by the app (before decoding)
    t_decoded: float         # now() when image was ready
    t_capture: float | None  # now() when its first USB packet arrived (uvcgrab only)
    t_ready: float | None    # now() when the driver had the complete frame (uvcgrab only)
    skipped: int = 0         # latest mode: frames dropped just before this one
    native: tuple = (0, 0)   # (w, h) the receiver sent, before any size= scaling

    def age(self) -> float:
        """Seconds from the first USB packet (or from reception) until now."""
        return now() - (self.t_capture if self.t_capture is not None else self.t_received)


@dataclass
class _Raw:
    data: np.ndarray  # uint8 payload
    w: int
    h: int
    fourcc: bytes
    seq: int
    t_received: float
    t_capture: float | None
    t_ready: float | None


class _Source:
    color = "bgr"
    size: tuple | None = None

    def read_raw(self) -> _Raw | None:
        raise NotImplementedError

    def decode(self, r: _Raw) -> np.ndarray | None:
        return r.data

    def close(self) -> None:
        pass

    def _frame(self, r: _Raw, skipped: int = 0) -> Frame | None:
        image = self.decode(r)
        if image is None:
            return None
        native = (r.w, r.h)
        if self.size and self.color != "raw" and (image.shape[1], image.shape[0]) != tuple(self.size):
            image = cv2.resize(image, tuple(self.size), interpolation=cv2.INTER_LINEAR)
        return Frame(image, r.seq, r.t_received, now(), r.t_capture, r.t_ready, skipped, native)

    def read(self) -> Frame | None:
        while (r := self.read_raw()) is not None:
            if (f := self._frame(r)) is not None:
                return f
        return None

    def frames(self, latest: bool = False) -> Iterator[Frame]:
        if not latest:
            while (f := self.read()) is not None:
                yield f
            return
        # a reader thread keeps only the newest undecoded frame; the consumer decodes just what it takes
        box: dict = {"r": None, "done": False, "skipped": 0}
        cond = threading.Condition()

        def pump() -> None:
            realtime_thread()
            while (r := self.read_raw()) is not None:
                with cond:
                    if box["r"] is not None:
                        box["skipped"] += 1
                    box["r"] = r
                    cond.notify()
            with cond:
                box["done"] = True
                cond.notify()

        threading.Thread(target=pump, daemon=True).start()
        skipped = 0
        while True:
            with cond:
                while box["r"] is None and not box["done"]:
                    cond.wait()
                if box["r"] is None:
                    return
                r, box["r"] = box["r"], None
                skipped += box["skipped"]
                box["skipped"] = 0
            if (f := self._frame(r, skipped)) is not None:
                skipped = 0
                yield f
            else:
                skipped += 1

    def __enter__(self):
        return self

    def __exit__(self, *exc) -> None:
        self.close()


class UvcgrabSource(_Source):
    """Frames from `sudo uvcgrab` (HDR=1 stream). sudo asks for the password on the terminal.

    frame_index: a size such as "640x480" (default) gets that size in either firmware mode, so the pipeline
    always sees the same frame size even though the receiver can come up in a different mode after every
    session. With a live camera (30 fps) 640x480 frames are complete in MJPEG mode; in YUY2 mode they should fit
    the USB bandwidth too (~18 MB/s), but without a signal (49 fps) they are cut short and dropped, so nothing
    arrives. "352x288" is complete in every case and a little faster. None picks the largest frame that is
    complete without a signal (352x288 in YUY2, 640x480 in MJPEG); a number picks that frame index.
    stream: read an already recorded/produced HDR stream instead of starting uvcgrab (for tests).
    """

    def __init__(self, frame_index: int | str | None = "640x480", color: str = "bgr", size: tuple | None = None,
                 pad: bool = False, stream: BinaryIO | None = None, log: str = os.path.join(HERE, "last.log")):
        self.color = color
        self.size = size
        self.proc = None
        if stream is None:
            subprocess.run(["sudo", "-v"], check=True)  # password prompt before the stream starts
            # index 0 lets uvcgrab pick from the mode the receiver is in when it starts: the mode can change
            # between sessions, so asking --info beforehand races with it
            self.proc = subprocess.Popen(
                ["sudo", "HDR=1", f"PAD={'1' if pad else ''}", UVCGRAB, str(frame_index or 0)],
                stdout=subprocess.PIPE, stderr=open(log, "w"), bufsize=0)
            stream = self.proc.stdout
        self.stream = stream
        self.seq = 0
        self._hd = bytearray(HEADER.size)

    def _fill(self, buf) -> bool:
        view, got = memoryview(buf).cast("B"), 0
        while got < len(view):
            n = self.stream.readinto(view[got:])
            if not n:
                return False
            got += n
        return True

    def read_raw(self) -> _Raw | None:
        if not self._fill(self._hd):
            return None
        magic, length, w, h, fourcc, t_first, t_ready = HEADER.unpack(self._hd)
        if magic != b"FPV1":
            raise IOError("lost sync with the uvcgrab stream")
        data = np.empty(length, np.uint8)  # a fresh buffer: the consumer may still hold the previous one
        if not self._fill(data):
            return None
        self.seq += 1
        return _Raw(data, w, h, fourcc, self.seq, now(), t_first, t_ready)

    def decode(self, r: _Raw) -> np.ndarray | None:
        if r.fourcc == b"YUY2":
            yuyv = r.data.reshape(r.h, r.w, 2)
            if self.color == "gray":
                return yuyv[:, :, 0]  # the Y plane, no computation
            if self.color == "raw":
                return yuyv
            return cv2.cvtColor(yuyv, cv2.COLOR_YUV2RGB_YUYV if self.color == "rgb" else cv2.COLOR_YUV2BGR_YUYV)
        if self.color == "raw":
            return r.data
        flag = {"gray": cv2.IMREAD_GRAYSCALE, "rgb": cv2.IMREAD_COLOR_RGB}.get(self.color, cv2.IMREAD_COLOR)
        return cv2.imdecode(r.data, flag)

    def close(self) -> None:
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()  # sudo passes it on; uvcgrab stops and hands the receiver back to macOS
            try:
                self.proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.proc.kill()


class AVFoundationSource(_Source):
    """Frames through OpenCV and the macOS camera driver. Works in MJPEG mode, and in YUY2 mode at 352x288.
    ~1-2 frames more latency than uvcgrab, and no capture timestamps.

    index: AVFoundation device index, in the order `ffmpeg -f avfoundation -list_devices true -i ""` prints;
    None looks the receiver up there by name.
    """

    def __init__(self, index: int | None = None, width: int = 640, height: int = 480, color: str = "bgr",
                 size: tuple | None = None):
        if index is None:
            index = find_avfoundation_index()
        self.color = color
        self.size = size
        self.cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise IOError(f"could not open AVFoundation device {index}")
        self.seq = 0

    def read_raw(self) -> _Raw | None:
        ok, image = self.cap.read()
        if not ok:
            return None
        self.seq += 1
        return _Raw(image, image.shape[1], image.shape[0], b"BGR3", self.seq, now(), None, None)

    def decode(self, r: _Raw) -> np.ndarray:
        if self.color == "gray":
            return cv2.cvtColor(r.data, cv2.COLOR_BGR2GRAY)
        return cv2.cvtColor(r.data, cv2.COLOR_BGR2RGB) if self.color == "rgb" else r.data


def find_avfoundation_index(name: str = "USB2.0 PC CAMERA") -> int:
    out = subprocess.run(["ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
                         capture_output=True, text=True).stderr
    for line in out.splitlines():
        if "audio devices" in line:
            break
        if name in line and "] [" in line:
            return int(line.rsplit("] [", 1)[1].split("]", 1)[0])
    raise IOError(f"{name} not found among AVFoundation video devices")


def open_receiver(driver: str = "uvcgrab", **kw) -> _Source:
    """driver: "uvcgrab" (lowest latency, sudo) or "avfoundation" (no sudo)."""
    return UvcgrabSource(**kw) if driver == "uvcgrab" else AVFoundationSource(**kw)
