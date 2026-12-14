"""
realsense_camera_node.py

Contrairement a UGREEN (verrouillee par face_id.py), la RealSense n'a
qu'un seul proprietaire aujourd'hui (_capture_rs_loop dans
vision_server.py) -- elle peut devenir un vrai noeud ROS2 sans rien
casser. Meme logique de reconnexion/hardware_reset que l'original,
reprise telle quelle (auto-detection du device, retry 10x/5s, reset apres
3 timeouts consecutifs).

Topic publie : /g1/camera/realsense/image (sensor_msgs/Image)
Topic souscrit : /g1/vision/pause (std_msgs/Bool) -- remplace l'ancien
    fichier /tmp/vision_pause utilise par le mini-jeu RPS pour stopper la
    capture. Si tu gardes rps_controller.py tel quel, fais-le publier sur
    ce topic au lieu d'ecrire le fichier (petit changement a faire cote
    RPS, non inclus ici -- hors perimetre "couche vision").
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge

try:
    import pyrealsense2 as rs
    _HAS_REALSENSE = True
except ImportError:
    _HAS_REALSENSE = False


class RealsenseCameraNode(Node):

    def __init__(self):
        super().__init__('realsense_camera_node')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)

        self._pub = self.create_publisher(Image, '/g1/camera/realsense/image', 5)
        self._bridge = CvBridge()
        self._paused = False
        self.create_subscription(Bool, '/g1/vision/pause', self._on_pause, 5)

        if not _HAS_REALSENSE:
            self.get_logger().warn('pyrealsense2 absent -- noeud inactif')
            self._pipe = None
            return

        self._width = self.get_parameter('width').value
        self._height = self.get_parameter('height').value
        self._fps = self.get_parameter('fps').value
        self._cfg = None
        self._pipe = self._open()

        # boucle de capture dans un timer rapide (equivalent au while True
        # de _capture_rs_loop, mais integre a l'executor ROS2)
        self._timeout_streak = 0
        self._timer = self.create_timer(0.01, self._tick)

    def _on_pause(self, msg: Bool):
        self._paused = bool(msg.data)

    def _open(self):
        for attempt in range(10):
            try:
                ctx = rs.context()
                devices = ctx.query_devices()
                if len(devices) == 0:
                    raise RuntimeError('aucun device RealSense detecte')
                serial = devices[0].get_info(rs.camera_info.serial_number)
                p = rs.pipeline()
                cfg = rs.config()
                cfg.enable_device(serial)
                cfg.enable_stream(rs.stream.color, self._width, self._height, rs.format.bgr8, 30)
                p.start(cfg)
                self._cfg = cfg
                self.get_logger().info(f'RealSense {serial} demarree')
                return p
            except Exception as e:
                if attempt < 9:
                    self.get_logger().warn(f'tentative {attempt+1}/10 ({e}) -- retry 5s')
                    time.sleep(5)
                else:
                    self.get_logger().error('RealSense indisponible')
                    return None

    def _tick(self):
        if self._pipe is None or self._paused:
            return
        try:
            frames = self._pipe.wait_for_frames(timeout_ms=5000)
            color_f = frames.get_color_frame()
            if not color_f:
                return
            self._timeout_streak = 0
            frame = np.asanyarray(color_f.get_data())
            msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'realsense_camera'
            self._pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'erreur capture : {e}')
            self._timeout_streak += 1
            if self._timeout_streak >= 3:
                self.get_logger().warn('3 timeouts -- hardware_reset...')
                try:
                    self._pipe.stop()
                    ctx2 = rs.context()
                    devs = ctx2.query_devices()
                    if len(devs) > 0:
                        devs[0].hardware_reset()
                    time.sleep(4)
                    self._pipe.start(self._cfg)
                    self.get_logger().info('reprise apres reset')
                except Exception as re:
                    self.get_logger().error(f'reset echoue ({re}) -- retry 5s')
                    time.sleep(5)
                self._timeout_streak = 0


def main():
    rclpy.init()
    node = RealsenseCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
