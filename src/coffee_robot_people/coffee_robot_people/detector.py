"""Finds people in a picture with a small neural network (YOLOX-Tiny)."""
import cv2
import numpy as np

SIZE = 416  # the network was trained on pictures of this size


class Detector:
    def __init__(self, model, confidence, threads=2):
        cv2.setNumThreads(threads)  # leave processor cores for navigation
        self.confidence = confidence
        self.net = cv2.dnn.readNetFromONNX(str(model))
        # The network looks for people from many points in the picture: a fine grid for small
        # people and coarser grids for big ones. Its answers are relative to these points.
        points, steps = [], []
        for step in (8, 16, 32):
            ys, xs = np.mgrid[:SIZE // step, :SIZE // step]
            points.append(np.stack([xs, ys], -1).reshape(-1, 2))
            steps.append(np.full((xs.size, 1), step))
        self.points, self.steps = np.concatenate(points), np.concatenate(steps)

    def __call__(self, picture):
        """Return a list of (left, top, right, bottom, confidence). Grey pictures work too."""
        if picture.ndim == 2:
            picture = cv2.cvtColor(picture, cv2.COLOR_GRAY2BGR)
        height, width = picture.shape[:2]
        scale = min(SIZE / height, SIZE / width)
        small = cv2.resize(picture, (int(width * scale), int(height * scale)))
        square = np.full((SIZE, SIZE, 3), 114, np.float32)
        square[:small.shape[0], :small.shape[1]] = small
        self.net.setInput(cv2.dnn.blobFromImage(square))
        out = self.net.forward()[0]
        # Columns: centre x, centre y, width, height, "there is something", "it is a person"
        sure = out[:, 4] * out[:, 5]
        keep = sure > self.confidence
        if not keep.any():
            return []
        centre = (out[keep, :2] + self.points[keep]) * self.steps[keep]
        size = np.exp(out[keep, 2:4]) * self.steps[keep]
        boxes, sure = np.hstack([centre - size / 2, size]) / scale, sure[keep]
        # One person is found several times; keep only the best box of each
        best = cv2.dnn.NMSBoxes(boxes.tolist(), sure.tolist(), self.confidence, 0.5)
        return [(*boxes[i][:2], *(boxes[i][:2] + boxes[i][2:]), float(sure[i]))
                for i in np.array(best).ravel()]


def locate(box, depth, fx, fy, cx, cy, max_distance):
    """Where is the person, seen from the camera? Returns (right, down, forward) or None."""
    left, top, right, bottom = box[:4]
    # Only the middle of the box: its edges show the background
    w, h = right - left, bottom - top
    x1, x2 = int(max(left + 0.3 * w, 0)), int(right - 0.3 * w) + 1
    y1, y2 = int(max(top + 0.2 * h, 0)), int(bottom - 0.3 * h) + 1
    part = depth[y1:y2, x1:x2]
    part = part[np.isfinite(part) & (part > 0.1)]
    if part.size < 10:
        return None
    # The person is in front of the wall behind them, so prefer the closer part
    forward = float(np.percentile(part, 30))
    if forward > max_distance:
        return None
    u, v = (left + right) / 2, (y1 + y2) / 2
    return (u - cx) * forward / fx, (v - cy) * forward / fy, forward
