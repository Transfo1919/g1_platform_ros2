"""
merge_node.py -- Remplace _merge_and_write() de vision_server.py.

Fusionne les detections de toutes les cameras publiees en topics
(aujourd'hui : ugreen seule, la RealSense n'en publie pas -- reservee au
QR, comme avant), trie par confiance, tronque a MAX_OBJECTS, republie sur
un topic unique.

Topic publie : /g1/vision/detections/merged (g1_vision_msgs/DetectionArray)
"""
import rclpy
from rclpy.node import Node

from g1_vision_msgs.msg import DetectionArray


class MergeNode(Node):

    def __init__(self):
        super().__init__('vision_merge_node')
        self.declare_parameter('max_objects', 5)
        self._max_objects = self.get_parameter('max_objects').value

        self._latest = {}  # cam -> list[Detection]
        self._pub = self.create_publisher(DetectionArray, '/g1/vision/detections/merged', 5)

        # Ajoute ici une souscription /g1/vision/detections/realsense le
        # jour ou une detection tourne aussi sur cette camera (desactivee
        # aujourd'hui, comme dans vision_server.py d'origine).
        self.create_subscription(
            DetectionArray, '/g1/vision/detections/ugreen',
            lambda msg: self._on_dets('ugreen', msg), 5)

    def _on_dets(self, cam, msg: DetectionArray):
        self._latest[cam] = list(msg.detections)
        self._merge_and_publish()

    def _merge_and_publish(self):
        all_dets = []
        for dets in self._latest.values():
            all_dets.extend(dets)
        all_dets.sort(key=lambda d: d.conf, reverse=True)

        out = DetectionArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.detections = all_dets[:self._max_objects]
        self._pub.publish(out)


def main():
    rclpy.init()
    node = MergeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
