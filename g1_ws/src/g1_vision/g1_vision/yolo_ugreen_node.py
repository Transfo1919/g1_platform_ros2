"""
yolo_ugreen_node.py -- Remplace le thread _yolo_ugreen_loop de
vision_server.py.

Meme comportement : inference toutes les YOLO_INTERVAL secondes (pas a
chaque frame recue -- borne la charge GPU, deja partagee avec face_id +
fall + fire), meme format de detection (label/conf/x/y/cam), meme
mecanisme de pause. Seule la source change : abonnement au topic
/g1/camera/ugreen/image au lieu de cv2.imread('/tmp/latest_ugreen.jpg')
a chaque tick.
"""
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from ultralytics import YOLO

from g1_vision_msgs.msg import Detection, DetectionArray


class YoloUgreenNode(Node):

    def __init__(self):
        super().__init__('yolo_ugreen_node')
        self.declare_parameter('model_path', '/home/unitree/yolo26n.engine')
        self.declare_parameter('confidence', 0.50)
        self.declare_parameter('interval_sec', 2.0)

        self._model = YOLO(self.get_parameter('model_path').value)
        self._confidence = self.get_parameter('confidence').value
        interval = self.get_parameter('interval_sec').value

        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest_frame = None
        self._paused = False

        self.create_subscription(Image, '/g1/camera/ugreen/image', self._on_frame, 5)
        self.create_subscription(Bool, '/g1/vision/pause', self._on_pause, 5)
        self._pub = self.create_publisher(DetectionArray, '/g1/vision/detections/ugreen', 5)
        self._stream_pub = self.create_publisher(Image, '/g1/vision/stream/ugreen', 2)

        self._timer = self.create_timer(interval, self._infer)
        self.get_logger().info('YOLO UGREEN pret')

    def _on_frame(self, msg: Image):
        with self._lock:
            self._latest_frame = msg

    def _on_pause(self, msg: Bool):
        self._paused = bool(msg.data)

    def _infer(self):
        if self._paused:
            return
        with self._lock:
            frame_msg = self._latest_frame
        if frame_msg is None:
            # equivalent de "face_id pas encore demarre" avant : on publie
            # une liste vide plutot que de ne rien publier (le merge_node
            # a besoin d'un etat, meme vide, pour ne pas rester bloque sur
            # une ancienne detection perimee)
            self._publish([], frame_msg)
            return

        frame = self._bridge.imgmsg_to_cv2(frame_msg, desired_encoding='bgr8')
        results = self._model(frame, conf=self._confidence, verbose=False)
        r = results[0]

        dets = []
        if r.boxes is not None:
            for box in r.boxes:
                cls = int(box.cls[0])
                conf = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                dets.append({
                    'label': self._model.names[cls],
                    'conf': round(conf, 2),
                    'x': (x1 + x2) // 2,
                    'y': (y1 + y2) // 2,
                })

        self._publish(dets, frame_msg)

        # image annotee pour debug (rqt_image_view), remplace le flux
        # MJPEG que vision_server.py servait directement
        ann = r.plot()
        ann_msg = self._bridge.cv2_to_imgmsg(ann, encoding='bgr8')
        ann_msg.header = frame_msg.header
        self._stream_pub.publish(ann_msg)

        self.get_logger().info(f'{len(dets)} objet(s)')

    def _publish(self, dets, frame_msg):
        out = DetectionArray()
        out.header.stamp = self.get_clock().now().to_msg()
        for d in dets:
            det = Detection()
            det.label = d['label']
            det.conf = d['conf']
            det.x = d['x']
            det.y = d['y']
            det.cam = 'ugreen'
            out.detections.append(det)
        self._pub.publish(out)


def main():
    rclpy.init()
    node = YoloUgreenNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
