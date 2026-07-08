# spearhead_cam_detection

ROS1 (Noetic) camera image-processing package for a **Global Shutter** camera
(published by `usb_cam`). The goal is to detect the black target circle on the
spearhead box and report its position `(x, y)`.

Built with the same **Pipe-Filter** architecture as the `rs_*` detection
packages: the node keeps the latest frame, then `process()` runs it through a
short, ordered chain of small filter methods `_xxx(img, ...) -> img`.

> **Current state — Stage 1:** subscribe the **compressed** stream, decode, and
> **crop** to a pixel ROI. The remaining stages (gray → black threshold →
> morphology → circle finding → `(x, y)`) and calibration are added later.

---

## Pipeline Overview

```
[usb_cam]
   │ /usb_cam/image_raw/compressed   (sensor_msgs/CompressedImage, JPEG)
   ▼
[spearhead_cam_detector]
   │  callback: decode (cv_bridge) -> BGR, keep latest frame
   │
   │  process() @ ~process_rate:
   │     └─► _crop   (pixel AABB ROI)         ← Stage 1 (done)
   │         · _to_gray / _black_threshold / _morph / _find_circle  ← (next)
   │
   ├── /spearhead_cam/image_debug    (Image — full frame + ROI rectangle, cyan)
   └── /spearhead_cam/image_cropped  (Image — cropped ROI)
```

The node subscribes the **compressed** topic (JPEG, ~tens of KB/frame) instead
of `image_raw` (2.76 MB/frame at 1280×720 `rgb8`) to keep bandwidth/latency low;
`cv_bridge` decodes it to BGR transparently.

---

## Node: `spearhead_detector.py`

### Subscribed topics

| Topic | Type | Description |
|---|---|---|
| `~topic` (default `/usb_cam/image_raw/compressed`) | `sensor_msgs/CompressedImage` | Global-shutter camera stream (JPEG) |

### Published topics

| Topic | Type | Description |
|---|---|---|
| `/spearhead_cam/image_debug` | `sensor_msgs/Image` | Full frame with the ROI rectangle drawn (cyan) |
| `/spearhead_cam/image_cropped` | `sensor_msgs/Image` | The cropped ROI (input to the next stages) |

### Parameters

| Param | Default | Description |
|---|---|---|
| `~topic` | `/usb_cam/image_raw/compressed` | Input compressed-image topic |
| `~frame_id` | `head_camera` | `frame_id` stamped on published images |
| `~process_rate` | `30.0` | Pipeline tick rate (Hz) |
| `~crop_min` | `[320, 120]` | ROI top-left corner `[u, v]` in pixels |
| `~crop_max` | `[1120, 660]` | ROI bottom-right corner `[u, v]` in pixels |

`crop_min` / `crop_max` are passed as `<rosparam>` lists (same convention as the
`rs_*` AABB crops) and are clamped to the image bounds inside `_crop`.

---

## Build

```bash
cd ~/programming/iRAP_2026/tpa2026_ws
catkin_make
source devel/setup.bash
```

## Run

```bash
roslaunch spearhead_cam_detection spearhead_cam.launch
```

## Tune the ROI

```bash
# watch the ROI rectangle on the live frame
rqt_image_view /spearhead_cam/image_debug
# watch the cropped result
rqt_image_view /spearhead_cam/image_cropped

# move the crop without editing code
rosparam set /spearhead_cam_detector/crop_min "[400, 150]"   # (re-launch to apply)
```

> Params are read once at startup. After changing them in the launch file (or via
> `rosparam set`), restart the node to apply.

---

## Dependencies

| Package | Used for |
|---|---|
| `rospy` | ROS Python client |
| `sensor_msgs` | `CompressedImage`, `Image` |
| `std_msgs` / `geometry_msgs` | position output (added with the detection stages) |
| `cv_bridge` | ROS image ⇄ OpenCV conversion |
| `numpy`, `opencv-python` | image processing |

---

## Roadmap

1. **Stage 1 (done):** compressed subscribe → decode → crop.
2. **Detection:** gray → black threshold → morphology → contour filter
   (circularity / aspect / fill, ported from `camtest.py`) → pick best circle.
3. **Output:** publish `/spearhead_cam/position` (`Float32MultiArray [x, y, found]`).
4. **Calibration (last):** map pixel `(u, v)` → real-world `(X, Y)` in a single
   `pixel_to_world()` hook; the message shape stays the same.
