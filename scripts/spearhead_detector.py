#!/usr/bin/env python3

import threading
from typing import Optional

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image, CameraInfo
from std_msgs.msg import Float32MultiArray
from dynamic_reconfigure.server import Server
from spearhead_cam_detection.cfg import SpearheadCamConfig


class SpearheadCamDetector:
    def __init__(self) -> None:
        rospy.init_node("spearhead_cam_detector", anonymous=False)

        self.topic = rospy.get_param("~topic", "/usb_cam/image_raw/compressed")
        self.process_rate = rospy.get_param("~process_rate", 30.0)
        self.frame_id = rospy.get_param("~frame_id", "head_camera")

        self.crop_min = np.asarray(
            rospy.get_param("~crop_min", [180, 120]), dtype=int
        )
        self.crop_max = np.asarray(
            rospy.get_param("~crop_max", [540, 320]), dtype=int
        )

        self.black_thresh = 60
        self.blur_ksize = 5
        self.min_area = 500          # px^2
        self.min_circularity = 0.80  # 4*pi*A/P^2, 1.0 = perfect circle
        self.max_aspect = 1.30       # long/short side of minAreaRect
        self.min_fill = 0.80         # area / enclosing-circle area

        self.K = None
        self.D = None
        self.circle_diameter = float(rospy.get_param("~circle_diameter_m", 0.020))

        self._morph_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self._cand_noise_floor = 20  # 
        self.bridge = CvBridge()
        self.frame_raw: Optional[np.ndarray] = None   # (H, W, 3) BGR uint8
        self.lock = threading.Lock()

        # -- I/O --
        self.sub = rospy.Subscriber(
            self.topic, CompressedImage, self.callback,
            queue_size=1, buff_size=2 ** 24,          # big buffer: frames are ~MB
        )
        self.caminfo_sub = rospy.Subscriber(
            rospy.get_param("~camera_info_topic", "/usb_cam/camera_info"),
            CameraInfo, self._caminfo_cb, queue_size=1,
        )
        self.debug_pub = rospy.Publisher(
            "/spearhead_cam/image_debug", Image, queue_size=1
        )
        self.crop_pub = rospy.Publisher(
            "/spearhead_cam/image_cropped", Image, queue_size=1
        )
        self.gray_pub = rospy.Publisher(
            "/spearhead_cam/image_gray", Image, queue_size=1
        )
        self.mask_pub = rospy.Publisher(
            "/spearhead_cam/image_mask", Image, queue_size=1
        )
        self.pos_pub = rospy.Publisher(
            "/spearhead_cam/position", Float32MultiArray, queue_size=1
        )
        self.cand_pub = rospy.Publisher(
            "/spearhead_cam/image_candidates", Image, queue_size=1
        )

        # dynamic_reconfigure — realtime tuning. Open with:
        #   rosrun rqt_reconfigure rqt_reconfigure
        # The constructor calls _reconfigure_cb once now, so the attributes above
        # are overwritten with the real startup values before process() runs.
        self.dyn_srv = Server(SpearheadCamConfig, self._reconfigure_cb)

        rospy.loginfo("<<< spearhead_cam_detector started — sub %s >>>", self.topic)
        rospy.loginfo("range-from-size: circle diameter = %.1f mm (output: X,Y,Z metres, "
                      "camera optical frame)", self.circle_diameter * 1000.0)

    # ---------------- I/O ----------------
    def callback(self, msg: CompressedImage) -> None:
        img = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        with self.lock:
            self.frame_raw = img

    def _caminfo_cb(self, msg: CameraInfo) -> None:
        """Grab the intrinsics produced by the camera calibration (K, D)."""
        self.K = np.array(msg.K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.D, dtype=np.float64)

    def _reconfigure_cb(self, config, level):
        """Called once at startup and on every rqt_reconfigure edit (in a separate
        thread). Scalar int assignment is atomic under the GIL, so process() reads
        these without a lock."""
        self.black_thresh = config.black_thresh
        ksize = config.blur_ksize
        if ksize % 2 == 0:                  # GaussianBlur requires an odd kernel
            ksize += 1
            config.blur_ksize = ksize       # snap slider back so rqt shows the real value
        self.blur_ksize = ksize
        self.min_area = config.min_area
        self.min_circularity = config.min_circularity
        self.max_aspect = config.max_aspect
        self.min_fill = config.min_fill
        rospy.loginfo(
            "reconfigure -> thr=%d blur=%d area=%d circ=%.2f aspect=%.2f fill=%.2f",
            self.black_thresh, self.blur_ksize, self.min_area,
            self.min_circularity, self.max_aspect, self.min_fill,
        )
        return config

    # ---------------- Pipeline stages ----------------
    def _crop(self, img: np.ndarray, crop_min: np.ndarray,
              crop_max: np.ndarray) -> np.ndarray:
        """Clamp the ROI to the image and return the cropped view."""
        h, w = img.shape[:2]
        u0 = int(np.clip(crop_min[0], 0, w - 1))
        v0 = int(np.clip(crop_min[1], 0, h - 1))
        u1 = int(np.clip(crop_max[0], u0 + 1, w))
        v1 = int(np.clip(crop_max[1], v0 + 1, h))
        return img[v0:v1, u0:u1]

    def _to_gray(self, img: np.ndarray) -> np.ndarray:
        """Drop colour — circle detection only needs intensity ("how dark")."""
        return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

    def _gaussian_blur(self, img: np.ndarray, ksize: int) -> np.ndarray:
        return cv2.GaussianBlur(img, (ksize, ksize), 0)

    def _black_threshold(self, gray: np.ndarray) -> np.ndarray:
        _, mask = cv2.threshold(
            gray, self.black_thresh, 255, cv2.THRESH_BINARY_INV
        )
        return mask

    def _morph(self, mask: np.ndarray) -> np.ndarray:
        k = self._morph_kernel
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
        return mask

    def _find_circle(self, mask: np.ndarray):
        """Pick the best black circle in the mask.
        Four shape gates reject non-circular blobs; the survivor with the highest
        circularity*fill score wins.
        """
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        candidates = []
        best = None
        best_score = -1.0
        best_i = -1
        for c in contours:
            area = cv2.contourArea(c)
            if area < self._cand_noise_floor:
                continue  
            info = {"contour": c, "area": area, "circ": 0.0, "aspect": 0.0,
                    "fill": 0.0, "center": None, "radius": 0, "verdict": "area"}

            peri = cv2.arcLength(c, True)
            if area < self.min_area or peri == 0:
                candidates.append(info); continue

            info["circ"] = 4.0 * np.pi * area / (peri * peri)
            if info["circ"] < self.min_circularity:
                info["verdict"] = "circ"; candidates.append(info); continue

            (_, (w, h), _) = cv2.minAreaRect(c)
            if min(w, h) == 0:
                info["verdict"] = "aspect"; candidates.append(info); continue
            info["aspect"] = max(w, h) / min(w, h)
            if info["aspect"] > self.max_aspect:
                info["verdict"] = "aspect"; candidates.append(info); continue

            (_, _), radius = cv2.minEnclosingCircle(c)
            if radius <= 0:
                info["verdict"] = "fill"; candidates.append(info); continue
            info["radius"] = int(radius)
            info["fill"] = area / (np.pi * radius * radius)
            if info["fill"] < self.min_fill:
                info["verdict"] = "fill"; candidates.append(info); continue

            M = cv2.moments(c)
            if M["m00"] == 0:
                info["verdict"] = "fill"; candidates.append(info); continue
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            info["center"] = (cx, cy)
            info["verdict"] = "pass"
            candidates.append(info)

            score = info["circ"] * info["fill"]
            if score > best_score:
                best_score = score
                best = (cx, cy, int(radius))
                best_i = len(candidates) - 1

        if best_i >= 0:
            candidates[best_i]["verdict"] = "selected"
        return best, candidates

    def _pixel_to_target(self, u: float, v: float, radius_px: float):
        """RANGE-FROM-SIZE: a circle of known real diameter -> (X, Y, Z) in the
        camera optical frame (X right, Y down, Z forward), metres.

          Z = fx * D_real / (2 * radius_px)     
          X = (u - cx) * Z / fx              
          Y = (v - cy) * Z / fy
        """
        if self.K is None or radius_px <= 0:
            return None
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        # undistort the centre (tiny effect on this low-distortion lens, but correct)
        pt = np.array([[[float(u), float(v)]]], dtype=np.float64)
        uu, vv = cv2.undistortPoints(pt, self.K, self.D, P=self.K)[0, 0]
        Z = fx * self.circle_diameter / (2.0 * radius_px)   # forward range (m)
        X = (uu - cx) * Z / fx
        Y = (vv - cy) * Z / fy
        return float(X), float(Y), float(Z)

    # ---------------- Publish ----------------
    def _publish_debug(self, full: np.ndarray, circle_full=None, target=None) -> None:
      
        vis = full.copy()
        h, w = vis.shape[:2]
        font = cv2.FONT_HERSHEY_SIMPLEX
        p0 = (int(np.clip(self.crop_min[0], 0, w - 1)),
              int(np.clip(self.crop_min[1], 0, h - 1)))
        p1 = (int(np.clip(self.crop_max[0], 0, w - 1)),
              int(np.clip(self.crop_max[1], 0, h - 1)))
        cv2.rectangle(vis, p0, p1, (0, 255, 255), 2)
        if circle_full is not None:
            x, y, r = circle_full
            cv2.circle(vis, (x, y), r, (0, 255, 0), 2)
            cv2.circle(vis, (x, y), 4, (0, 0, 255), -1)
            cv2.putText(vis, "(%d,%d)px" % (x, y), (x + 8, y - 10), font, 0.5,
                        (0, 0, 255), 1)
            if target is not None:
                X, Y, Z = target
                dist = float(np.sqrt(X * X + Y * Y + Z * Z))   # straight-line range
                cv2.putText(vis, "Z=%.2f m" % Z, (x + 8, y + 16), font, 0.7,
                            (0, 255, 0), 2)
                cv2.putText(vis, "dist=%.2f m" % dist, (x + 8, y + 38), font, 0.55,
                            (0, 255, 0), 2)
                cv2.putText(vis, "X%.2f Y%.2f" % (X, Y), (x + 8, y + 56), font, 0.45,
                            (200, 200, 200), 1)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(vis, "bgr8"))

    def _publish_cropped(self, cropped: np.ndarray) -> None:
        msg = self.bridge.cv2_to_imgmsg(cropped, "bgr8")
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        self.crop_pub.publish(msg)

    def _publish_gray(self, gray: np.ndarray) -> None:
        # single channel -> "mono8" (NOT "bgr8"), else cv_bridge errors on shape
        msg = self.bridge.cv2_to_imgmsg(gray, "mono8")
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        self.gray_pub.publish(msg)

    def _publish_mask(self, mask: np.ndarray) -> None:
        msg = self.bridge.cv2_to_imgmsg(mask, "mono8")   # binary mask is mono8 too
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        self.mask_pub.publish(msg)

    def _publish_position(self, x: float, y: float, z: float, found: bool) -> None:
        msg = Float32MultiArray()
        msg.data = [float(x), float(y), float(z), 1.0 if found else 0.0]
        self.pos_pub.publish(msg)

    # colour per verdict (BGR): what each contour was judged as
    _CAND_COLORS = {
        "selected": (0, 255, 0),     # green   — the chosen circle
        "pass":     (0, 255, 255),   # yellow  — passed all gates, just not best
        "circ":     (0, 128, 255),   # orange  — failed circularity
        "aspect":   (255, 255, 0),   # cyan    — failed aspect
        "fill":     (255, 0, 255),   # magenta — failed fill
        "area":     (130, 130, 130), # gray    — too small (area gate)
    }

    def _publish_candidates(self, cropped: np.ndarray, candidates: list) -> None:
        
        if self.cand_pub.get_num_connections() == 0:
            return   # nobody watching -> skip the drawing work
        vis = cropped.copy()
        for info in candidates:
            v = info["verdict"]
            col = self._CAND_COLORS.get(v, (0, 0, 255))
            cv2.drawContours(vis, [info["contour"]], -1, col, 2)
            if v in ("selected", "pass"):
                label = "%s c%.2f f%.2f" % ("SEL" if v == "selected" else "ok",
                                            info["circ"], info["fill"])
            elif v == "area":
                label = "area %d" % int(info["area"])
            elif v == "circ":
                label = "circ %.2f" % info["circ"]
            elif v == "aspect":
                label = "asp %.2f" % info["aspect"]
            elif v == "fill":
                label = "fill %.2f" % info["fill"]
            else:
                label = v
            x, y, _, _ = cv2.boundingRect(info["contour"])
            cv2.putText(vis, label, (x, max(y - 4, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        self.cand_pub.publish(self.bridge.cv2_to_imgmsg(vis, "bgr8"))

    # ---------------- Orchestrator ----------------
    def process(self) -> None:
        with self.lock:
            frame = self.frame_raw
        if frame is None:
            rospy.logwarn_throttle(0.5, "No image received yet")
            return

        # -- Main Pipeline --
        cropped = self._crop(frame, self.crop_min, self.crop_max)
        gray    = self._to_gray(cropped)
        blurred = self._gaussian_blur(gray, self.blur_ksize)
        mask    = self._black_threshold(blurred)
        mask    = self._morph(mask)
        circle, candidates = self._find_circle(mask)  # best + per-contour diagnostics
        # -------------------

        circle_full = None
        target = None
        if circle is not None:
            cx, cy, r = circle
            u = cx + int(self.crop_min[0])
            v = cy + int(self.crop_min[1])
            circle_full = (u, v, r)                  # pixels — for the debug overlay
            target = self._pixel_to_target(u, v, r)  # (X, Y, Z) metres, camera frame
            if target is not None:
                self._publish_position(target[0], target[1], target[2], found=True)
            else:
                rospy.logwarn_throttle(5.0, "no camera_info yet -> cannot localise target")
                self._publish_position(0.0, 0.0, 0.0, found=False)
        else:
            self._publish_position(0.0, 0.0, 0.0, found=False)

        self._publish_debug(frame, circle_full, target)
        self._publish_cropped(cropped)
        self._publish_gray(blurred)
        self._publish_mask(mask)
        self._publish_candidates(cropped, candidates)
        rospy.loginfo_throttle(
            1.0, "crop %dx%d -> %s",
            cropped.shape[1], cropped.shape[0],
            ("circle (%d,%d) r=%d" % circle_full) if circle_full else "no circle",
        )

    # ---------------- Main loop ----------------
    def run(self) -> None:
        rate = rospy.Rate(self.process_rate)
        while not rospy.is_shutdown():
            self.process()
            rate.sleep()


if __name__ == "__main__":
    try:
        SpearheadCamDetector().run()
    except rospy.ROSInterruptException:
        pass
