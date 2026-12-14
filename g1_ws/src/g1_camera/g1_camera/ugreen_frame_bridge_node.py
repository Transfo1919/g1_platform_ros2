"""
ugreen_frame_bridge_node.py

Ne touche PAS a face_id.py : cette camera est possedee exclusivement par
face_id.py (pipeline InsightFace/CUDA deja valide en prod, cf. commentaire
d'origine "evite le conflit camera avec face_id qui possede /dev/video0 en
exclusivite"). Reecrire ce pipeline pour qu'il publie directement sur ROS2
demanderait rclpy dans l'environnement miniconda/CUDA -- trop risque pour
le gain.

A la place : ce noeud (leger, cv2 seulement, tourne sous python3.8 comme
avant) relit le meme fichier /tmp/latest_ugreen.jpg que lisaient deja
individuellement vision_server.py, fall_detection et fire_detection, et le
republie UNE FOIS en topic ROS2. Les 3 consommateurs n'ont plus chacun leur
propre polling de fichier -- ils s'abonnent au topic.

Topic publie : /g1/camera/ugreen/image (sensor_msgs/Image)
"""
import os
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class UgreenFrameBridgeNode(Node):

    def __init__(self):
        super().__init__('ugreen_frame_bridge_node')
        self.declare_parameter('frame_path', '/tmp/latest_ugreen.jpg')
        self.declare_parameter('rate_hz', 10.0)  # republie au rythme du fichier ; les
                                                   # abonnes (YOLO a 2s, chute a 4fps...)
                                                   # cadencent eux-memes leur propre traitement

        self._path = self.get_parameter('frame_path').value
        rate = self.get_parameter('rate_hz').value

        self._pub = self.create_publisher(Image, '/g1/camera/ugreen/image', 5)
        self._bridge = CvBridge()
        self._last_mtime = None

        self._timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'Pont UGREEN actif : {self._path} -> /g1/camera/ugreen/image')

    def _tick(self):
        if not os.path.exists(self._path):
            return
        try:
            mtime = os.path.getmtime(self._path)
        except OSError:
            return
        if mtime == self._last_mtime:
            return  # meme frame que la derniere fois, pas de republication inutile
        self._last_mtime = mtime

        frame = cv2.imread(self._path)
        if frame is None:
            return  # fichier en cours d'ecriture (meme garde qu'avant, cv2.imread renvoie None)

        msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ugreen_camera'
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = UgreenFrameBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
