"""Find people in a picture with YOLOv8n. No ROS in here."""
import cv2
import numpy as np

WIDTH, HEIGHT = 320, 192    # the picture size that the model file was made for
MIN_SCORE = 0.2             # 0 to 1: ignore anything YOLO is less sure of
MAX_OVERLAP = 0.5           # boxes that overlap more than this are one person


def decode(raw):
    """
    Turn the model's raw numbers into boxes and scores.

    YOLO looks at the picture in cells of 8, 16 and 32 pixels. For each cell
    it gives 64 numbers for the box's four edges, then one "person" score.
    """
    raw = raw[0]
    centres, sizes = [], []
    for size in (8, 16, 32):
        ys, xs = np.mgrid[0:HEIGHT // size, 0:WIDTH // size]
        centres.append(np.stack([xs.ravel(), ys.ravel()], 1) + 0.5)
        sizes.append(np.full(xs.size, size))
    centres = np.concatenate(centres)
    sizes = np.concatenate(sizes)[:, None]

    # Each edge is 16 votes for its distance from the cell: take the average
    votes = raw[:64].reshape(4, 16, -1)
    votes = np.exp(votes - votes.max(1, keepdims=True))
    edges = (votes * np.arange(16)[None, :, None]).sum(1) / votes.sum(1)
    boxes = np.concatenate(
        [centres - edges[:2].T, centres + edges[2:].T], 1) * sizes
    return boxes, 1 / (1 + np.exp(-raw[64]))


class PersonDetector:
    """Runs the model with OpenCV, on the processor."""

    def __init__(self, model_file):
        self.net = cv2.dnn.readNetFromONNX(str(model_file))

    def find(self, picture):
        """Return [(left, top, right, bottom, score)] for a BGR picture."""
        height, width = picture.shape[:2]
        scale = min(WIDTH / width, HEIGHT / height)
        small = cv2.resize(
            picture, (round(width * scale), round(height * scale)))
        left = (WIDTH - small.shape[1]) // 2
        top = (HEIGHT - small.shape[0]) // 2
        padded = np.full((HEIGHT, WIDTH, 3), 114, np.uint8)     # grey edges
        padded[top:top + small.shape[0], left:left + small.shape[1]] = small

        self.net.setInput(cv2.dnn.blobFromImage(padded, 1 / 255, swapRB=True))
        boxes, scores = decode(self.net.forward())
        good = scores > MIN_SCORE
        boxes, scores = boxes[good], scores[good]
        if not len(boxes):
            return []

        # Back to the pixels of the original picture
        boxes = (boxes - [left, top, left, top]) / scale
        boxes = np.clip(boxes, 0, [width, height, width, height])
        corner_and_size = np.concatenate(
            [boxes[:, :2], boxes[:, 2:] - boxes[:, :2]], 1)
        keep = cv2.dnn.NMSBoxes(
            corner_and_size.tolist(), scores.tolist(), MIN_SCORE, MAX_OVERLAP)
        return [(*map(float, boxes[i]), float(scores[i]))
                for i in np.array(keep).ravel()]
