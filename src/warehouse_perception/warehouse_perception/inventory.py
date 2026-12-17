"""Classify each docking observation using RGB detections and metric depth."""
import json
import math
import cv2
import numpy as np


def clear_deck(sample, shelf, height=.74):
    """Reject missing depth, incomplete shelf views and unexplained high points."""
    _, depth, k, rotation, translation = sample
    # Project a lattice covering all feasible box centres onto the actual depth image.
    xs, ys = np.meshgrid(np.linspace(-.34, -.27, 6), np.linspace(-.15, .15, 16))
    grid = np.column_stack((xs.ravel()+shelf[0], ys.ravel()+shelf[1],
                            np.full(xs.size, height)))
    optical = (grid-translation) @ rotation
    if not np.all(optical[:, 2] > 0):
        return False
    u = np.rint(k[0]*optical[:, 0]/optical[:, 2]+k[2]).astype(int)
    v = np.rint(k[4]*optical[:, 1]/optical[:, 2]+k[5]).astype(int)
    if (u < 0).any() or (u >= depth.shape[1]).any() or (v < 0).any() or (v >= depth.shape[0]).any():
        return False
    return np.mean(np.abs(depth[v, u]-optical[:, 2]) < .026) >= .96


def inspect(io, shelf, output, vision):
    """Use fresh frames only. Ambiguity and missing depth never count as empty."""
    output.mkdir(parents=True)
    samples = vision.capture(io, count=4)
    cv2.imwrite(str(output / 'camera.png'), samples[-1][0])
    result = vision.detect([s[0] for s in samples])
    hits, clear = [], 0
    for sample, boxes in zip(samples, result['boxes'], strict=True):
        if not boxes and clear_deck(sample, shelf):
            clear += 1
        if len(boxes) != 1:
            continue
        try:
            center = vision.estimate_center(*sample[1:], boxes[0]['bbox'], shelf)
        except ValueError:
            continue
        hits.append((center, boxes[0], sample[0]))
    row = dict(state='uncertain', clear_frames=clear, frames=len(hits), device=result['device'])
    if clear >= 3 and not hits and not any(result['boxes']):
        row.update(state='empty')
    if len(hits) >= 3:
        center = np.median([h[0] for h in hits], axis=0)
        if all(math.dist(h[0], center) <= .01 for h in hits):
            _, best, image = max(hits, key=lambda h: h[1]['confidence'])
            row.update(state='available', category='box', position=center.tolist(),
                       confidence=best['confidence'])
            x1, y1, x2, y2 = map(round, best['bbox'])
            view = image.copy()
            cv2.rectangle(view, (x1, y1), (x2, y2), (50, 220, 100), 2)
            cv2.imwrite(str(output / 'detection.png'), view)
    (output / 'vision.json').write_text(json.dumps(dict(row, detections=result['boxes']), indent=2))
    return row
