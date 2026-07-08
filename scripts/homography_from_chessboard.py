#!/usr/bin/env python3

import numpy as np
import cv2
import rospy
from sensor_msgs.msg import CompressedImage, CameraInfo
from cv_bridge import CvBridge

BOARD = (7, 5)     # inner corners (cols, rows) — your board
SQUARE = 0.025     # metres per square


class Grabber:
    def __init__(self) -> None:
        rospy.init_node("homography_from_chessboard")
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.done = False
        self.img_topic = rospy.get_param("~topic", "/usb_cam/image_raw/compressed")
        self.ci_topic = rospy.get_param("~camera_info_topic", "/usb_cam/camera_info")
        rospy.Subscriber(self.ci_topic, CameraInfo, self._ci, queue_size=1)
        rospy.Subscriber(self.img_topic, CompressedImage, self._img,
                         queue_size=1, buff_size=2 ** 24)
        rospy.loginfo("waiting for a frame with the %dx%d board in view...", *BOARD)

    def _ci(self, m: CameraInfo) -> None:
        self.K = np.array(m.K, dtype=np.float64).reshape(3, 3)
        self.D = np.array(m.D, dtype=np.float64)

    def _img(self, m: CompressedImage) -> None:
        if self.done:
            return
        if self.K is None:
            rospy.logwarn_throttle(2.0, "no camera_info yet — is the calibration loaded?")
            return
        img = self.bridge.compressed_imgmsg_to_cv2(m, "bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCorners(gray, BOARD, None)
        if not ok:
            rospy.loginfo_throttle(2.0, "board not found — fix board flatness / lighting / fully in view")
            return
        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
        )

        # world points on the plane (board frame): col*SQUARE -> X, row*SQUARE -> Y
        objp = np.zeros((BOARD[0] * BOARD[1], 2), np.float32)
        objp[:, :2] = np.mgrid[0:BOARD[0], 0:BOARD[1]].T.reshape(-1, 2) * SQUARE

        und = cv2.undistortPoints(corners, self.K, self.D, P=self.K).reshape(-1, 2)
        H, _ = cv2.findHomography(und, objp)

        proj = cv2.perspectiveTransform(und.reshape(-1, 1, 2), H).reshape(-1, 2)
        err = np.linalg.norm(proj - objp, axis=1)

        flat = ", ".join("%.10f" % v for v in H.flatten())
        print("\n=== paste into spearhead_cam.launch ===")
        print('  <rosparam param="homography">[%s]</rosparam>' % flat)
        print("\nfit error: max=%.4f m   mean=%.4f m   (want max < 0.005 m)" %
              (err.max(), err.mean()))

        # debug image: corners + origin + axes so you can read the frame
        vis = img.copy()
        cv2.drawChessboardCorners(vis, BOARD, corners, ok)
        o = tuple(corners[0, 0].astype(int))                       # (0,0)
        xend = tuple(corners[BOARD[0] - 1, 0].astype(int))         # +X (end of row 0)
        yend = tuple(corners[BOARD[0] * (BOARD[1] - 1), 0].astype(int))  # +Y (start of last row)
        cv2.arrowedLine(vis, o, xend, (0, 0, 255), 2)
        cv2.putText(vis, "+X", xend, cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.arrowedLine(vis, o, yend, (0, 255, 0), 2)
        cv2.putText(vis, "+Y", yend, cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.circle(vis, o, 6, (255, 0, 255), -1)
        cv2.putText(vis, "(0,0)", o, cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 255), 2)
        cv2.imwrite("/tmp/homography_debug.png", vis)
        print("saved /tmp/homography_debug.png — check the +X / +Y arrows + origin")

        self.done = True
        rospy.signal_shutdown("done")


if __name__ == "__main__":
    Grabber()
    rospy.spin()
