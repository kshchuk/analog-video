#!/usr/bin/env python3
"""Show receiver frames through fpvcap with per-stage latency on top: a template for a real-time CV pipeline.

usage: python3 cv_demo.py [uvcgrab|avfoundation] [bgr|rgb|gray] [frame_index|WxH]     q or Ctrl-C quits
"""
import sys
import time

import cv2

from fpvcap import now, open_receiver, realtime_thread


def main() -> None:
    driver = sys.argv[1] if len(sys.argv) > 1 else "uvcgrab"
    color = sys.argv[2] if len(sys.argv) > 2 else "bgr"
    kw = {"color": color}
    if len(sys.argv) > 3 and driver == "uvcgrab":
        kw["frame_index"] = sys.argv[3]  # a number, or a size such as 352x288

    realtime_thread()
    with open_receiver(driver, **kw) as cap:
        shown, t0, skipped = 0, time.time(), 0
        for f in cap.frames(latest=True):
            # --- the CV pipeline goes here, on f.image; its result is as fresh as f.age() ---
            t_done = now()
            skipped += f.skipped
            shown += 1
            if f.image.ndim == 2:
                img = cv2.cvtColor(f.image, cv2.COLOR_GRAY2BGR)
            else:  # imshow wants BGR; copy so the overlay doesn't draw into the pipeline's frame
                img = cv2.cvtColor(f.image, cv2.COLOR_RGB2BGR) if color == "rgb" else f.image.copy()
            lines = [f"{img.shape[1]}x{img.shape[0]} {color}  {shown / max(time.time() - t0, 1e-6):4.1f} fps  skipped {skipped}"]
            if f.t_capture is not None:
                lines += [f"USB first packet -> frame ready {1000 * (f.t_ready - f.t_capture):5.1f} ms",
                          f"frame ready -> in Python        {1000 * (f.t_received - f.t_ready):5.1f} ms",
                          f"decode                          {1000 * (f.t_decoded - f.t_received):5.1f} ms",
                          f"USB first packet -> pipeline    {1000 * (t_done - f.t_capture):5.1f} ms"]
            for i, text in enumerate(lines):
                cv2.putText(img, text, (8, 18 + 16 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            cv2.imshow("fpv", img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break


try:
    main()
except KeyboardInterrupt:
    pass  # Ctrl-C quits like q; leaving the with-block already handed the receiver back
cv2.destroyAllWindows()
