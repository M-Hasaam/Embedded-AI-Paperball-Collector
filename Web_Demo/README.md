# Paper-ball detector test page

A single static page (`index.html`) that runs a YOLO11n paper-ball model (640x640, 1 class, `models/*.onnx`) in the browser with
onnxruntime-web (WASM, loaded from a CDN). It opens the phone camera, draws the boxes live and shows the time per frame.
"Pick photo" tests one picture; the confidence slider shows weaker detections. No picture leaves the device.

* Needs HTTPS (or localhost) for the camera: iOS Safari refuses the camera on plain http.
* A **Model** switch picks between `v2.1` (default), `v2.2` (newer, still being tested) and `v2.0`; the first load of each downloads about 10 MB, switching back is instant. `?model=v2.0` selects one, `?model=<url>` loads another ONNX file (same input/output shape); `?image=<url>` runs once on a picture.
* The files in `models/` are web copies of the release models with the weights stored at half precision (5.4 MB instead of 10.7 MB; `tools/web_model/half_weights.py` makes one; the browser converts them back to full precision when it loads them, and the scores differ by less than 0.01). The page downloads only the model you pick, shows the progress, and keeps it on the device so it downloads once. If you replace a model file, change `REV` at the top of `index.html` so devices fetch the new one.
* To add a model, put the `.onnx` export in `models/` and add it to the `MODELS` list at the top of the script in `index.html`. Ultralytics YOLO11 is AGPL-3.0.
* Speed: one thread of WASM, so a few frames per second on a phone. The Android app uses LiteRT and is faster.

## Obstacle finder (`arena.html`)

Two photos (the empty floor, then with obstacles, all 4 tape corners in view) give the top view of the marked rectangle with a
red rectangle on each obstacle. It runs the dashboard's own `helpers/arena.py` and `helpers/arena_obstacles.py` in the browser
with Pyodide (loaded from a CDN); `arena_web.py` is the glue. No picture leaves the device. The Pages workflow copies the two
modules to `py/`. To try it from a checkout, serve the repository root (`python -m http.server`) and open
`/Web_Demo/arena.html`.

The photos come from the page's own camera or from files. **Try with demo photos** uses `assets/arena-empty.jpg` and
`assets/arena-obstacles.jpg` (180 x 300 cm; everything outside the taped area is blurred, so no one in the room can be made out).
A tab bar at the bottom of both pages switches between them.
