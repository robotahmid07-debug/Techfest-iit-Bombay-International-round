SIGN TEMPLATES (optional but strongly recommended)
==================================================
The sign detector works out of the box with built-in drawings (BFMC-style: red octagon STOP,
red circle no-entry, blue P, blue pedestrian, blue one-way arrow, blue roundabout arrows,
yellow diamond priority, green highway signs). YOUR printed signs may look different, so:

1. Photograph or crop each real sign (face only, tight, front-on, 100-300 px) from the
   organiser's TrafficSign.pdf. Save PNG files in THIS folder named exactly:

     stop.png  noentry.png  parking.png  crosswalk.png  oneway.png  roundabout.png
     priority.png  highway_entry.png  highway_exit.png

   (several variants are allowed: stop__2.png, stop-night.png ...  "oneway" is auto-rotated
   in 4 directions.)  Any kind you do not provide keeps its built-in drawing.
   Without highway_entry/highway_exit crops any green sign just TOGGLES highway mode.

2. Restart. The start-up log / overlay shows which templates were used.

OPTIONAL: YOLO / ONNX backend
-----------------------------
Train a YOLOv8-nano on photos of your signs (export: imgsz=320, format=onnx), then copy:
   pi/models/signs.onnx      and      pi/models/signs.names   (one class name per line, in
                                                              training order, using the
                                                              names above, e.g. "stop")
config.yaml  sign.backend:  auto (use ONNX if present, classical fills gaps) | classical | onnx
The classical detector keeps running next to it unless backend=onnx.
