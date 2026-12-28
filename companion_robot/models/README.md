# The files in this folder

| File | What it is | Licence |
| --- | --- | --- |
| `man.sdf` | The drawn man of the simulation | Apache-2.0, like the package |
| `yolov8n_person.onnx` | YOLOv8n, which finds people in a picture | AGPL-3.0 |
| `make_model.py` | The program that made it from the original | AGPL-3.0 |

YOLOv8n is by Ultralytics: https://github.com/ultralytics/ultralytics. We changed it on 27 December 2026.
Our file keeps only the score for "person", takes pictures of 320 x 192, and leaves out the last steps,
which `yolo.py` does itself. `make_model.py` repeats the change.

The full text of the AGPL-3.0 is in `LICENSE-AGPL-3.0.txt`. Read it before you pass the model on, or let
others use the robot's page over a network. Ultralytics also sells a licence for products.
