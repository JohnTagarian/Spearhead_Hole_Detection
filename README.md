# spearhead_cam_detection

ROS1 Noetic package for detecting the black circular target on the spearhead box
from a `usb_cam` global-shutter camera stream.

The detector subscribes to the compressed camera image, crops a region of
interest, segments dark blobs, filters contours by circular shape, and publishes
the selected target as `[X, Y, Z, found]` in the camera optical frame.

---

## Pipeline

```text
/usb_cam/image_raw/compressed
        |
        v
spearhead_cam_detector
        |
        +-- decode CompressedImage -> BGR
        +-- crop ROI
        +-- grayscale
        +-- Gaussian blur
        +-- black threshold
        +-- morphology open/close
        +-- contour gates: area, circularity, aspect ratio, fill
        +-- range-from-size using /usb_cam/camera_info
        |
        +--> /spearhead_cam/position
        +--> /spearhead_cam/image_debug
        +--> /spearhead_cam/image_cropped
        +--> /spearhead_cam/image_gray
        +--> /spearhead_cam/image_mask
        +--> /spearhead_cam/image_candidates
```

Position is computed from the apparent pixel radius of a known-size circle:

```text
Z = fx * circle_diameter / (2 * radius_px)
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
```

The output frame convention follows the camera optical frame: `X` right, `Y`
down, `Z` forward. Camera intrinsics are read from `sensor_msgs/CameraInfo`.

---

## Build

```bash
cd ~/programming/iRAP_2026/tpa2026_ws
catkin_make
source devel/setup.bash
```

---

## Run

Start the camera/calibration publisher first, then run:

```bash
roslaunch spearhead_cam_detection spearhead_cam.launch
```

Useful viewers:

```bash
rqt_image_view /spearhead_cam/image_debug
rqt_image_view /spearhead_cam/image_mask
rqt_image_view /spearhead_cam/image_candidates
rostopic echo /spearhead_cam/position
```

For live tuning:

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

---

## Main Node

`scripts/spearhead_detector.py`

### Subscribed Topics

| Topic | Type | Description |
|---|---|---|
| `~topic` | `sensor_msgs/CompressedImage` | Input camera image. Default: `/usb_cam/image_raw/compressed` |
| `~camera_info_topic` | `sensor_msgs/CameraInfo` | Camera intrinsics. Default: `/usb_cam/camera_info` |

### Published Topics

| Topic | Type | Description |
|---|---|---|
| `/spearhead_cam/position` | `std_msgs/Float32MultiArray` | `[X, Y, Z, found]`, metres, camera optical frame |
| `/spearhead_cam/image_debug` | `sensor_msgs/Image` | Full image with ROI, selected circle, pixel center, and range overlay |
| `/spearhead_cam/image_cropped` | `sensor_msgs/Image` | Cropped ROI in BGR |
| `/spearhead_cam/image_gray` | `sensor_msgs/Image` | Blurred grayscale ROI |
| `/spearhead_cam/image_mask` | `sensor_msgs/Image` | Binary black-object mask |
| `/spearhead_cam/image_candidates` | `sensor_msgs/Image` | Candidate contour diagnostics, published only when viewed |

When no valid circle is found, or when no `CameraInfo` has arrived yet,
`/spearhead_cam/position` publishes:

```text
[0.0, 0.0, 0.0, 0.0]
```

When a target is found:

```text
[X, Y, Z, 1.0]
```

---

## Launch Parameters

Defined in `launch/spearhead_cam.launch`.

| Param | Launch value | Description |
|---|---:|---|
| `~topic` | `/usb_cam/image_raw/compressed` | Input compressed image topic |
| `~frame_id` | `head_camera` | `frame_id` used on debug image outputs |
| `~process_rate` | `30.0` | Detector loop rate in Hz |
| `~crop_min` | `[80, 80]` | ROI top-left pixel `[u, v]` |
| `~crop_max` | `[680, 400]` | ROI bottom-right pixel `[u, v]`; clamped to image bounds |
| `~circle_diameter_m` | `0.020` | Real black-circle diameter in metres |

The node has built-in crop defaults of `[180, 120]` to `[540, 320]`, but the
launch file overrides them. Crop parameters are read at startup, so edit the
launch file and restart the node after changing them.

Example:

```bash
rosnode kill /spearhead_cam_detector
roslaunch spearhead_cam_detection spearhead_cam.launch
```

---

## Dynamic Reconfigure

Runtime tuning is provided by `cfg/SpearheadCam.cfg`.

| Parameter | Default | Range | Description |
|---|---:|---:|---|
| `black_thresh` | `60` | `0..255` | Pixel intensity below this is treated as black |
| `blur_ksize` | `5` | `1..31` | Gaussian blur kernel; even values are snapped to odd |
| `min_area` | `500` | `0..50000` | Minimum contour area in px^2 |
| `min_circularity` | `0.80` | `0.0..1.0` | Minimum `4*pi*A/P^2` score |
| `max_aspect` | `1.30` | `1.0..5.0` | Maximum long/short side ratio |
| `min_fill` | `0.80` | `0.0..1.0` | Minimum contour area divided by enclosing-circle area |

Open:

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

Then select `/spearhead_cam_detector`.

---

## Candidate Debug Colors

`/spearhead_cam/image_candidates` draws every contour that passes the small noise
floor, with the rejection reason:

| Color | Meaning |
|---|---|
| Green | selected best circle |
| Yellow | passed all gates but was not selected |
| Gray | too small / area gate |
| Orange | failed circularity |
| Cyan | failed aspect ratio |
| Magenta | failed fill ratio |

---

## Calibration Notes

The detector needs a valid `/usb_cam/camera_info` message to compute `X, Y, Z`.
Without it, circle detection can still appear in the debug image, but position
will publish `found = 0.0`.

Two helper scripts are included for plane/homography experiments:

| Script | Purpose |
|---|---|
| `scripts/compute_homography.py` | Computes a homography from manually entered pixel/world correspondences |
| `scripts/homography_from_chessboard.py` | Computes a homography from a visible chessboard and saves `/tmp/homography_debug.png` |

The current detector uses range-from-size, not the homography output.

---

## Dependencies

ROS packages:

```text
rospy
std_msgs
sensor_msgs
geometry_msgs
cv_bridge
dynamic_reconfigure
```

Python/OpenCV:

```text
numpy
opencv-python
```
