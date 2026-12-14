"""Camera backends: OpenCVCamera, RealSenseCamera, SharedFrameCamera, and CameraFactory."""
import logging
import os
import time
from abc import ABC, abstractmethod
from typing import Optional, Union

import cv2
import numpy as np

logger = logging.getLogger(__name__)


class BaseCamera(ABC):
    @abstractmethod
    def read(self) -> Optional[np.ndarray]:
        """Return a BGR frame or None on failure."""

    @abstractmethod
    def reconnect(self) -> None:
        """Attempt to re-open the camera source."""

    @abstractmethod
    def release(self) -> None:
        """Release hardware resources."""


class OpenCVCamera(BaseCamera):
    """USB, file, or RTSP camera via cv2.VideoCapture."""

    def __init__(self, source: Union[int, str], width: int, height: int, fps: int) -> None:
        self._source = source
        self._width = width
        self._height = height
        self._fps = fps
        self._cap: Optional[cv2.VideoCapture] = None
        self._open()

    def _open(self) -> None:
        self._cap = cv2.VideoCapture(self._source)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
        self._cap.set(cv2.CAP_PROP_FPS, self._fps)
        # Prime the driver: discard up to 5 frames until one succeeds
        for _ in range(5):
            ok, _ = self._cap.read()
            if ok:
                break
            time.sleep(0.2)

    def read(self) -> Optional[np.ndarray]:
        if self._cap is None or not self._cap.isOpened():
            return None
        ok, frame = self._cap.read()
        return frame if ok else None

    def reconnect(self) -> None:
        logger.warning("OpenCVCamera: reconnecting to source %s", self._source)
        if self._cap:
            self._cap.release()
        self._open()

    def release(self) -> None:
        if self._cap:
            self._cap.release()
            self._cap = None


class RealSenseCamera(BaseCamera):
    """Intel RealSense D435i via pyrealsense2 (lazy import)."""

    def __init__(self, width: int, height: int, fps: int) -> None:
        import pyrealsense2 as rs  # lazy — not available on non-Jetson machines

        self._rs = rs
        self._width = width
        self._height = height
        self._fps = fps
        self._pipeline: Optional[object] = None
        self._open()

    def _open(self) -> None:
        pipeline = self._rs.pipeline()
        cfg = self._rs.config()
        cfg.enable_stream(self._rs.stream.color, self._width, self._height, self._rs.format.bgr8, self._fps)
        pipeline.start(cfg)
        self._pipeline = pipeline

    def read(self) -> Optional[np.ndarray]:
        if self._pipeline is None:
            return None
        frames = self._pipeline.wait_for_frames(timeout_ms=5000)
        color = frames.get_color_frame()
        if not color:
            return None
        return np.asanyarray(color.get_data())

    def reconnect(self) -> None:
        logger.warning("RealSenseCamera: reconnecting")
        self.release()
        self._open()

    def release(self) -> None:
        if self._pipeline:
            self._pipeline.stop()
            self._pipeline = None


class SharedFrameCamera(BaseCamera):
    """Lit la frame partagée écrite par un autre process (ex: face_id.py sur le G1
    écrit /tmp/latest_ugreen.jpg). Aucune ouverture directe de /dev/video* — évite
    le conflit caméra avec face_id qui possède /dev/video0 en exclusivité.

    Le débit est cadencé sur `fps` (comme une vraie caméra) pour borner la charge GPU :
    inutile de relire le même fichier plus vite que face_id ne l'écrit.
    """

    def __init__(self, path: str, fps: int) -> None:
        self._path = path
        self._min_dt = 1.0 / fps if fps and fps > 0 else 0.0
        self._last = 0.0

    def read(self) -> Optional[np.ndarray]:
        dt = time.monotonic() - self._last
        if dt < self._min_dt:
            time.sleep(self._min_dt - dt)
        self._last = time.monotonic()
        if not os.path.exists(self._path):
            return None
        return cv2.imread(self._path)  # None si fichier en cours d'écriture

    def reconnect(self) -> None:
        # Source fichier : rien à rouvrir, on attend simplement la prochaine frame.
        time.sleep(0.5)

    def release(self) -> None:
        pass


class RosTopicCamera(BaseCamera):
    """Meme role que SharedFrameCamera (lit une frame partagee sans ouvrir
    /dev/video*), mais s'abonne a un topic ROS2 (publie par
    g1_camera/ugreen_frame_bridge_node) au lieu de relire un fichier JPEG
    sur disque a chaque tick. Ajoute pour la migration ROS2 de la couche
    vision -- voir g1_vision_ros2/README.md.

    Cadence sur `fps` comme SharedFrameCamera, pour ne pas changer le
    comportement de detector.py qui appelle read() dans sa propre boucle.
    """

    def __init__(self, topic: str, fps: int) -> None:
        import threading
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge

        self._min_dt = 1.0 / fps if fps and fps > 0 else 0.0
        self._last = 0.0
        self._lock = threading.Lock()
        self._latest = None
        self._bridge = CvBridge()

        if not rclpy.ok():
            rclpy.init()

        node_name = f'ros_topic_camera_{topic.strip("/").replace("/", "_")}'
        self._node = Node(node_name)
        self._node.create_subscription(Image, topic, self._on_image, 5)

        self._executor_thread = threading.Thread(
            target=lambda: __import__('rclpy').spin(self._node), daemon=True)
        self._executor_thread.start()

    def _on_image(self, msg) -> None:
        with self._lock:
            self._latest = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def read(self) -> Optional[np.ndarray]:
        dt = time.monotonic() - self._last
        if dt < self._min_dt:
            time.sleep(self._min_dt - dt)
        self._last = time.monotonic()
        with self._lock:
            return None if self._latest is None else self._latest.copy()

    def reconnect(self) -> None:
        time.sleep(0.5)  # topic ROS2 : rien a rouvrir, on attend le prochain message

    def release(self) -> None:
        self._node.destroy_node()


class CameraFactory:
    @staticmethod
    def create(cfg: dict) -> BaseCamera:
        """Instantiate the correct camera from config['camera']."""
        cam = cfg["camera"]
        backend = cam["backend"]
        width, height, fps = cam["width"], cam["height"], cam["fps"]

        if backend == "realsense":
            return RealSenseCamera(width, height, fps)
        if backend == "opencv":
            return OpenCVCamera(cam["source"], width, height, fps)
        if backend == "shared_frame":
            return SharedFrameCamera(cam["path"], fps)
        if backend == "ros_topic":
            return RosTopicCamera(cam["topic"], fps)
        raise ValueError(f"Unknown camera backend: {backend!r}")
