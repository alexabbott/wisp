#!/usr/bin/env python3
"""Turns raw frames from ./preview into an MP4 and a contact sheet.

Usage: ./preview 10 30 | python3 make_preview.py out_prefix [fps]
Requires: numpy, opencv-python-headless
"""
import sys
import numpy as np
import cv2

prefix = sys.argv[1] if len(sys.argv) > 1 else "preview"
fps = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
W = H = 480
data = sys.stdin.buffer.read()
n = len(data) // (W * H * 3)
frames = np.frombuffer(data[: n * W * H * 3], np.uint8).reshape(n, H, W, 3)

# round display mask
yy, xx = np.mgrid[0:H, 0:W]
mask = ((xx - 239.5) ** 2 + (yy - 239.5) ** 2) < 240 ** 2

vw = cv2.VideoWriter(prefix + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
for f in frames:
    g = f.copy()
    g[~mask] = 0
    vw.write(cv2.cvtColor(g, cv2.COLOR_RGB2BGR))
vw.release()

# contact sheet: 24 evenly spaced frames, 6 columns
idx = np.linspace(0, n - 1, 24).astype(int)
tiles = []
for i in idx:
    g = frames[i].copy()
    g[~mask] = 0
    tiles.append(cv2.resize(cv2.cvtColor(g, cv2.COLOR_RGB2BGR), (240, 240), interpolation=cv2.INTER_AREA))
rows = [np.hstack(tiles[r * 6:(r + 1) * 6]) for r in range(4)]
cv2.imwrite(prefix + "_sheet.png", np.vstack(rows))
# a few full resolution stills
for k, i in enumerate(idx[::6]):
    g = frames[i].copy()
    g[~mask] = 0
    cv2.imwrite(f"{prefix}_still{k}.png", cv2.cvtColor(g, cv2.COLOR_RGB2BGR))
# consecutive frames for motion check
seq = [cv2.resize(cv2.cvtColor(frames[i], cv2.COLOR_RGB2BGR), (240, 240)) for i in range(min(n, 60), min(n, 72))]
if len(seq) == 12:
    cv2.imwrite(prefix + "_consec.png", np.vstack([np.hstack(seq[:6]), np.hstack(seq[6:])]))
print("wrote", n, "frames")
