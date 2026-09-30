# analog-video

Low-latency capture from a cheap **analog FPV video receiver** (5.8 GHz, USB "USB2.0 PC CAMERA", ARKMICRO chip)
on **macOS**, for a real-time computer-vision pipeline.

The receiver is a standard UVC camera, so macOS lists it — but through the stock camera driver it shows a green
band, black frames, or nothing at all, and it adds 1–2 frames of latency. This repo contains:

- **`uvcgrab`** — a user-space UVC driver (libusb) that takes the receiver away from the macOS driver, assembles
  frames itself and streams them with capture timestamps;
- **`fpvcap.py`** — a Python reader that hands frames to a CV pipeline as numpy arrays, always the newest one;
- viewing, recording and latency-measurement tools, plus notes on what the hardware actually does.

**Result:** a frame reaches the Python pipeline **≈18.5 ms after its first USB packet arrives**, of which ≈18 ms is
the chip itself sending the frame over USB. The macOS driver path is 23–41 ms slower.

> Tested on a MacBook Air (Apple Silicon), macOS 26, libusb 1.0.30, ffmpeg 8.1, Python 3.13 + OpenCV 4.13.
> So far only with the receiver's own output (static and its on-screen menu) — not yet with a live camera.

## Quick start

```bash
brew install libusb ffmpeg                # plus Xcode Command Line Tools
pip install numpy opencv-python           # OpenCV >= 4.10
make                                      # builds ./uvcgrab and ./avlat
python3 cv_demo.py                        # live view with per-stage latency drawn on the frame (asks for sudo)
```

In your pipeline:

```python
import sys; sys.path.insert(0, "/path/to/analog-video")
from fpvcap import open_receiver, realtime_thread

realtime_thread()                          # run this thread on performance cores
with open_receiver() as cap:               # = frame_index="352x288", color="bgr"
    for f in cap.frames(latest=True):      # always the newest frame; older ones are dropped, never queued
        result = process(f.image)          # numpy uint8, 288 x 352 x 3, BGR
        print(f.age() * 1000, "ms since the frame's first USB packet")
```

`uvcgrab` needs root (see [Why sudo](#why-sudo)); `open_receiver()` runs `sudo -v` first, so the password prompt
appears in your terminal before streaming starts.

## Hardware facts

| | |
|---|---|
| USB | vendor `0x18ec` (ARKMICRO), UVC 1.00, USB 2.0 High Speed, isochronous, max 3000 B per microframe (≈24 MB/s) |
| Frame rate | **~49 fps regardless of what is requested** — every frame is one PAL field (50 fields/s) |
| Vertical detail | ~288 real lines in every mode; 640x480 is the same field stretched by the chip |
| Extras | `USB2.0 MIC` audio device; an on-screen menu (frequency, signal level) while its button is pressed |

### Two firmware modes

The receiver enumerates in one of two modes, and **the mode can change on any re-enumeration** — including the
two that every `uvcgrab` session causes (taking the device, giving it back). No reliable way to pick the mode has
been found.

| | YUY2 mode | MJPEG mode |
|---|---|---|
| USB id | `18ec:3399` | `18ec:5850` |
| Sizes (frame index) | 1=640x480, 2=160x120, 3=176x144, 4=320x240, 5=352x288 | 1=640x480, 2=352x288 |
| 640x480 | **does not fit USB**: the chip sends ~69% of each frame | complete JPEGs, 100–145 KB |
| 352x288 | complete frames | complete frames |
| No signal | black (static only inside the cut-short 640x480 frames) | static |
| macOS driver | 352x288 works; 640x480 shows a green band or black | works |

**352x288 exists in both modes**, so it is the default: the pipeline always gets the same frame geometry.

## Latency

Measured on the receiver with `cv_demo.py` (49 complete fps, no errors):

| Stage | YUY2 352x288 | MJPEG 640x480 |
|---|---|---|
| first USB packet → frame complete in the driver | 18.0 ms | 18.0 ms |
| frame complete → read in Python | 0.3 ms | 0.1 ms |
| decode (gray) | 0.1 ms | 1.9–2.1 ms |
| **first USB packet → pipeline** | **18.4 ms** | **19.9–20.2 ms** |

Colour adds ≈0.03 ms for YUY2 (BGR/RGB conversion) and ≈0.1 ms for JPEG.

Driver comparison (MJPEG 640x480):

| Path | Measured | Result |
|---|---|---|
| `uvcgrab` | first USB packet → frame complete | ≈17.8 ms mean, ≤ 20 ms max |
| macOS / AVFoundation (`avlat`) | frame timestamp → app | 41 ms median, 55 ms p90, 59 ms max |

The ≈18 ms is the chip spreading each frame over its field period; no host-side change can shorten it.

What keeps the rest small:

- the USB event loop never waits for the consumer — frames go to a writer thread, header and payload in one `writev`;
- isochronous transfers of 8 microframes, so a finished frame waits ≤ 1 ms for its transfer to complete;
- `QOS_CLASS_USER_INTERACTIVE` on the driver's threads and on the Python reader (performance cores);
- Python reads each frame straight into a numpy buffer (`readinto`), and in `latest=True` mode only the frame the
  pipeline takes is ever decoded.

To measure camera-to-screen latency once a camera is available: put a millisecond stopwatch on the Mac's screen next
to the video window, point the FPV camera at it, and photograph both with a phone.

## `fpvcap.py`

```python
open_receiver()                          # uvcgrab, 352x288, BGR
open_receiver(color="rgb")               # "bgr" (default), "rgb", "gray", "raw"
open_receiver(size=(640, 480))           # scale every frame to this size; f.native tells what the receiver sent
open_receiver(frame_index=None)          # largest complete frame of the current mode (352x288 / 640x480)
open_receiver("avfoundation")            # OpenCV + macOS driver: no sudo, +1–2 frames, no capture timestamps

for f in cap.frames(latest=True):
    f.image, f.seq, f.skipped, f.native
    f.t_capture   # first USB packet of this frame (uvcgrab only), seconds on fpvcap.now()
    f.t_ready     # frame complete in the driver (uvcgrab only)
    f.t_received  # read in Python
    f.t_decoded   # f.image ready
    f.age()       # seconds since t_capture (or t_received)
```

- `color="gray"` in YUY2 mode is a zero-copy view of the Y plane.
- `size=(640, 480)` gives more horizontal detail in MJPEG mode and consistent coordinates in both modes (in YUY2
  mode it upscales 352x288, 0.03 ms).
- `fpvcap.now()` is `CLOCK_UPTIME_RAW`, the clock of all timestamps, so end-to-end latency of a pipeline result is
  `fpvcap.now() - f.t_capture`.

## `uvcgrab`

```
sudo ./uvcgrab [frame_index|WxH] > out   frames on stdout (raw yuyv422 or back-to-back JPEGs), stats on stderr;
                                         no argument = largest complete frame of the current mode
./uvcgrab --info [frame_index|WxH]       print mode and size, e.g. "yuyv422 352x288"          (no root)
./uvcgrab --fix                          make the receiver visible to macOS again             (no root)
./uvcgrab --mode mjpeg|yuyv              reset the receiver until it comes up in that mode     (no root)

env:  HDR=1    32-byte header before every frame (below)
      PAD=1    YUY2: also output cut-short frames, padded with black (shows the static at 640x480)
      SECS=n   stop after n seconds
      DEBUG=1  print the first USB payload headers
      ALT=n    force the streaming alt setting
```

With `HDR=1` every frame is preceded by a little-endian header:

| Bytes | Field |
|---|---|
| 0–3 | `FPV1` |
| 4–7 | u32 payload length |
| 8–11 | u16 width, u16 height |
| 12–15 | `YUY2` (raw yuyv422, w·h·2 bytes) or `MJPG` (one JPEG) |
| 16–23 | f64 time of the frame's first USB packet, seconds on `CLOCK_UPTIME_RAW` |
| 24–31 | f64 time the frame was complete |

Other tools:

| | |
|---|---|
| `cv_demo.py [uvcgrab\|avfoundation] [bgr\|rgb\|gray] [frame_index\|WxH]` | pipeline template; draws per-stage latency on the frame |
| `view.sh [frame_index]` | view through uvcgrab + ffplay (`PAD=1 ./view.sh 1` shows YUY2 static at 640x480) |
| `fpv.sh` / `fpv.sh rec [file]` | view / record through the macOS driver, no sudo (MJPEG mode) |
| `avlat [seconds]` | latency of the macOS AVFoundation path |

## Why sudo

macOS binds its own UVC driver to the receiver. libusb can take the device over (it re-enumerates it "captured"
for our process), but macOS only allows that for root. Without sudo, `open_receiver("avfoundation")` / `fpv.sh`
use the macOS driver instead, at 1–2 frames more latency.

To run a pipeline unattended you can allow just this binary in sudoers (`sudo visudo -f /etc/sudoers.d/uvcgrab`) —
that is a security decision for your machine.

## What we found

- **Green band / black / no static in YUY2 mode.** Uncompressed 640x480 at ~49 fps needs ~30 MB/s, the device's
  USB bandwidth is ~24 MB/s, so the chip sends frames cut short (~425 KB of 614 KB). The missing part is zeros, which
  YUY2 renders green. Without a signal the static lives only in these short frames, which macOS drops. On Linux the
  same receiver shows static — most likely because `uvcvideo` still delivers such frames (flagged as errors).
- **The device "disappears" after a session.** When `uvcgrab` hands it back, macOS leaves it unconfigured —
  on the bus, but invisible to AVFoundation; sometimes the chip even stalls `SET_CONFIGURATION`. `uvcgrab` now
  restores the configuration on exit (resetting the port if needed), and `./uvcgrab --fix` does it by hand.
- **Wedged stream.** Force-killing capture processes, or many port resets in a row, can leave the chip sending only
  short frames or frames with a horizontal wrap-around. Only physically replugging cures it; `uvcgrab` logs
  `receiver sends only short frames ...: unplug and replug it`. Quit viewers with `q`, not `kill -9`.
- **Doubled frequency in the menu** appeared only with cut-short YUY2 640x480 frames through the macOS driver; in
  MJPEG mode it shows once, as on Linux.
- Requested frame rates are ignored; image controls (brightness, contrast, …) are all at their defaults.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Receiver missing from the camera list, `receiver not found`, `not configured` | `./uvcgrab --fix`, else replug (click **Allow** if macOS asks to allow the accessory) |
| `waiting for the receiver` for a few seconds at start | normal: it is re-enumerating after the previous session |
| `--info` says `receiver not found` while a capture runs | normal: a captured device is hidden from other processes |
| No frames, `last.log` shows only `short=` and `receiver sends only short frames` | wedged chip: replug |
| Green band | YUY2 at 640x480 — use 352x288, or `PAD=1` to see the static |
| Black picture | no signal in YUY2 mode; a transmitter on the receiver's channel is needed |
| ffmpeg/ffplay hangs at start | another process holds the camera: find it with `ps aux \| grep ffmpeg` and quit it |
| `sudo` asks again in every terminal tab | macOS keeps sudo credentials per tab |
| `claim failed: LIBUSB_ERROR_ACCESS` | run with sudo and close other apps using the receiver |

## Open questions

- Live video: confirm YUY2 352x288 passes a real picture (it is black without a signal) and that colour is right.
- Camera-to-screen and camera-to-CV-result latency (needs a camera).
- What decides the firmware mode, and how to keep it fixed.
- What wedges the chip, and whether it can be reset without replugging.

A longer write-up in Ukrainian, with the whole debugging story: [docs/tutorial.uk.md](docs/tutorial.uk.md).
