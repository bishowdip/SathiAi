"""
Make yolov8n_person.onnx from Ultralytics' YOLOv8n.

It keeps only the score for "person". It also leaves out the last steps, which
OpenCV 4.6 can't run: yolo.py does those itself. It needs Ultralytics (tried
with version 8.4.30 and PyTorch 2.10), which the sandbox doesn't have. So run it
on another computer:

pip install ultralytics onnx
python3 make_model.py
"""
import types

import torch
from ultralytics import YOLO

WIDTH, HEIGHT = 320, 192    # as in yolo.py


def split(tensor, size, dim=0):
    """Cut a tensor into pieces, in a way that OpenCV 4.6 understands."""
    dim %= tensor.dim()
    whole = int(tensor.shape[dim])
    sizes = size if isinstance(size, (list, tuple)) else [int(size)] * (whole // int(size))
    pieces, start = [], 0
    for length in map(int, sizes):
        pieces.append(tensor[(slice(None),) * dim + (slice(start, start + length),)])
        start += length
    return tuple(pieces)


def raw_numbers(head, layers):
    """Return 64 numbers for the box and one "person" score, for each cell."""
    return torch.cat([
        torch.cat([head.cv2[i](layers[i]), head.cv3[i](layers[i])[:, :1]], 1).reshape(1, 65, -1)
        for i in range(3)], 2)


torch.Tensor.split = split
torch.Tensor.chunk = lambda self, count, dim=0: split(self, int(self.shape[dim]) // count, dim)
model = YOLO('yolov8n.pt').model.float().eval().fuse()      # it fetches this file the first time
model.model[-1].forward = types.MethodType(raw_numbers, model.model[-1])
torch.onnx.export(
    model, torch.zeros(1, 3, HEIGHT, WIDTH), 'yolov8n_person.onnx', opset_version=12,
    input_names=['images'], output_names=['raw'], do_constant_folding=True, dynamo=False)
