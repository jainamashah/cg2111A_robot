#!/usr/bin/env python3
"""
alex_camera.py - Camera helper for Sensor Mini-Project
Captures at 640x480, downsamples to terminal size for display.
"""
import os
os.environ["LIBCAMERA_LOG_LEVELS"] = "*:FATAL"

CAPTURE_WIDTH  = 640
CAPTURE_HEIGHT = 480

RENDER_WIDTH  = 80
RENDER_HEIGHT = 44

RESET = "\033[0m"

def cameraOpen():
    import logging
    logging.getLogger("picamera2").setLevel(logging.CRITICAL)
    from picamera2 import Picamera2
    import time
    cam = Picamera2()
    config = cam.create_still_configuration(
        main={"size": (RENDER_WIDTH, RENDER_HEIGHT), "format": "RGB888"}
    )
    cam.configure(config)
    cam.start()
    time.sleep(0.5)
    return cam

def cameraClose(cam):
    cam.stop()
    cam.close()

def captureFrame(cam):
    import numpy as np
    raw = cam.capture_array("main")
    # Rotate 180° to correct for inverted camera mounting
    return raw[::-1, ::-1, [2, 1, 0]]

def _downsample_greyscale(frame, out_w, out_h):
    import numpy as np
    in_h, in_w = frame.shape
    y_edges = np.linspace(0, in_h, out_h + 1, dtype=np.int32)
    x_edges = np.linspace(0, in_w, out_w + 1, dtype=np.int32)
    out = np.empty((out_h, out_w), dtype=np.uint8)
    for y in range(out_h):
        y0 = y_edges[y]
        y1 = max(y0 + 1, y_edges[y + 1])
        for x in range(out_w):
            x0 = x_edges[x]
            x1 = max(x0 + 1, x_edges[x + 1])
            block = frame[y0:y1, x0:x1]
            out[y, x] = np.uint8(block.mean())
    return out

def captureGreyscaleFrame(cam):
    import numpy as np
    rgb = captureFrame(cam)
    grey = (0.299 * rgb[:, :, 0] +
            0.587 * rgb[:, :, 1] +
            0.114 * rgb[:, :, 2]).astype(np.uint8)
    return _downsample_greyscale(grey, RENDER_WIDTH, RENDER_HEIGHT)

def renderGreyscaleFrame(frame):
    h, w = frame.shape
    rows = h // 2
    lines = []
    for r in range(rows):
        top = r * 2
        bot = top + 1
        line = ""
        for c in range(w):
            vt = int(frame[top, c])
            vb = int(frame[bot, c])
            line += f"\033[48;2;{vt};{vt};{vt}m\033[38;2;{vb};{vb};{vb}m▄{RESET}"
        lines.append(line)
    print("\n".join(lines))
