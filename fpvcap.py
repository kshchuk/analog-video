"""fpvcap: frames from the ARKMICRO analog FPV receiver for a real-time CV pipeline.

Two sources:
  UvcgrabSource       our libusb driver (uvcgrab): lowest latency, capture timestamps, needs sudo
  AVFoundationSource  OpenCV on the normal macOS camera driver: no sudo, no capture timestamps
  WsdrSource          an RTL8812BU Wi-Fi dongle as an SDR (wsdr_live): 60 fields/s, capture timestamps, no sudo

    from fpvcap import open_receiver
    with open_receiver() as cap:        # 640x480 BGR frames whichever mode the receiver is in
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

    frame_index: None (default) takes the largest frame the current firmware mode delivers complete: 640x480 in
    MJPEG mode, 352x288 in YUY2 mode (its 640x480 frames are always cut short, even with a live 30 fps camera).
    A size such as "352x288" gets that size in either mode; a number picks that frame index.
    size: scale every frame to this size (default 640x480), so the pipeline sees the same geometry whichever mode
    the receiver came up in; Frame.native says what it actually sent. None keeps the native size.
    stream: read an already recorded/produced HDR stream instead of starting uvcgrab (for tests).
    """

    def __init__(self, frame_index: int | str | None = None, color: str = "bgr", size: tuple | None = (640, 480),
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


class WsdrSource(UvcgrabSource):
    """Frames from an RTL8812BU Wi-Fi dongle used as an SDR (wsdr_live: wsdr-studio's receiver + fpvDROID decoder).

    No sudo. Each NTSC field is a frame (~59.94/s): 720x242 field lines (smooth=True: 720x484 edge-interpolated),
    scaled to size like the other sources. t_capture is when the field's first line was on air (CLOCK_UPTIME_RAW),
    t_ready when wsdr_live wrote it. The dongle comes up on USB 2 after every plug-in: it is switched to USB 3
    (wsdr_usbmode) and wsdr_live started again when it says so.
    freq: the VTX channel in Hz (E3 = 5665 MHz). gain: fixed RF gain in dB (6-10 best close by; higher overloads).
    """

    WSDR = os.path.expanduser(os.environ.get("WSDR_STUDIO", "~/tmp/wsdr/wsdr-studio"))

    def __init__(self, freq: float = 5665e6, gain: float = 10, color: str = "bgr", size: tuple | None = (640, 480),
                 smooth: bool = False, comb: bool = False, log: str = os.path.join(HERE, "wsdr_live.log")):
        self.color = color
        self.size = size
        self.seq = 0
        self._hd = bytearray(HEADER.size)
        cmd = [os.path.join(self.WSDR, "build", "wsdr_live"), "--freq", str(freq), "--gain", str(gain)]
        cmd += ["--smooth"] if smooth else []
        cmd += ["--comb"] if comb else []
        for attempt in range(2):
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=open(log, "a"), bufsize=0)
            self.stream = self.proc.stdout
            hd = self._peek()
            if hd is not None:
                self._first_hd = hd
                return
            code = self.proc.wait()
            if code == 4 and attempt == 0 and self._to_usb3():
                continue
            raise IOError(f"wsdr_live exited with {code} (see {log})")

    def _peek(self):
        """the first frame header (None: wsdr_live ended before any frame)"""
        return bytes(self._hd) if self._fill(self._hd) else None

    def read_raw(self) -> _Raw | None:
        if getattr(self, "_first_hd", None) is not None:
            self._first_hd = None  # already in self._hd
            magic, length, w, h, fourcc, t_first, t_ready = HEADER.unpack(self._hd)
            data = np.empty(length, np.uint8)
            if not self._fill(data):
                return None
            self.seq += 1
            return _Raw(data, w, h, fourcc, self.seq, now(), t_first, t_ready)
        return super().read_raw()

    @classmethod
    def _to_usb3(cls) -> bool:
        """switch the dongle (2357:0138 / pid 0xb812) to USB 3 with wsdr_usbmode; True when it came back on USB 3"""
        loc = cls._location()
        if loc is None:
            return False
        ports = ".".join(c for c in loc[2:] if c != "0")
        tool = os.path.join(cls.WSDR, "external", "wifi-sdr", "build", "wsdr_usbmode")
        subprocess.run([tool, "--bus", "0", "--port", ports, "--to", "3", "--pid", "0xb812"],
                       capture_output=True, timeout=60)
        for _ in range(30):
            time.sleep(0.5)
            if cls._superspeed():
                time.sleep(1.0)
                return True
        return False

    @staticmethod
    def _ioreg() -> str:
        return subprocess.run(["ioreg", "-p", "IOUSB", "-w0", "-l"], capture_output=True, text=True).stdout

    @classmethod
    def _location(cls) -> str | None:
        import re
        m = re.search(r"802\.11ac NIC@([0-9a-f]{8})", cls._ioreg())
        return m.group(1) if m else None

    @classmethod
    def _superspeed(cls) -> bool:
        import re
        text = cls._ioreg()
        i = text.find("802.11ac NIC@")
        if i < 0:
            return False
        m = re.search(r'"Device Speed" = (\d+)', text[i:i + 20000])
        return bool(m) and int(m.group(1)) >= 3  # 2: high speed (USB 2), 3: super speed (USB 3)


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
    """driver: "uvcgrab" (lowest latency, sudo), "avfoundation" (no sudo) or "wsdr" (RTL8812BU dongle as an SDR)."""
    if driver == "wsdr":
        return WsdrSource(**kw)
    return UvcgrabSource(**kw) if driver == "uvcgrab" else AVFoundationSource(**kw)
