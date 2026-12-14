"""
vision_http_bridge_node.py -- Garde l'interface HTTP de vision_server.py
identique (utile pour la tablette / le dashboard / tout ce qui appelle
deja http://<jetson>:8080), mais ne fait plus tourner YOLO lui-meme --
il ne fait plus que relayer ce que publient yolo_ugreen_node et
merge_node.

Ecrit toujours /tmp/vision_state.json (meme format qu'avant :
{"objects": [...], "ts": ...}) -- c'est le fichier que lit
tools/vision_tool.py cote agent. Zero changement necessaire dans
main.py ou les tools : ce noeud est un adaptateur, pas une rupture de
contrat.

Endpoints HTTP (port 8080, comme avant) :
  /stream            -> derniere frame annotee UGREEN (/g1/vision/stream/ugreen)
  /stream/realsense  -> derniere frame brute RealSense (/g1/camera/realsense/image)
  /detections        -> JSON, meme format qu'avant
"""
import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from flask import Flask, Response

from g1_vision_msgs.msg import DetectionArray

STATE_FILE = '/tmp/vision_state.json'
HTTP_PORT = 8080
QUALITY = 75


class VisionHttpBridgeNode(Node):

    def __init__(self):
        super().__init__('vision_http_bridge_node')
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._ann_ugreen = None
        self._raw_realsense = None
        self._detections = []

        self.create_subscription(Image, '/g1/vision/stream/ugreen', self._on_ugreen_stream, 2)
        self.create_subscription(Image, '/g1/camera/realsense/image', self._on_realsense, 2)
        self.create_subscription(DetectionArray, '/g1/vision/detections/merged', self._on_dets, 5)

    def _on_ugreen_stream(self, msg: Image):
        with self._lock:
            self._ann_ugreen = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _on_realsense(self, msg: Image):
        with self._lock:
            self._raw_realsense = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _on_dets(self, msg: DetectionArray):
        dets = [{'label': d.label, 'conf': d.conf, 'x': d.x, 'y': d.y, 'cam': d.cam}
                for d in msg.detections]
        with self._lock:
            self._detections = dets
        self._write_state(dets)

    def _write_state(self, dets):
        try:
            tmp = STATE_FILE + '.tmp'
            with open(tmp, 'w') as f:
                json.dump({'objects': dets, 'ts': time.time()}, f)
            os.replace(tmp, STATE_FILE)
        except Exception as e:
            self.get_logger().error(f'ecriture vision_state.json : {e}')

    def snapshot(self):
        with self._lock:
            return self._ann_ugreen, self._raw_realsense, list(self._detections)


app = Flask(__name__)
_node: 'VisionHttpBridgeNode' = None


def _gen(getter):
    while True:
        frame = getter()
        if frame is None:
            time.sleep(0.05)
            continue
        _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
        yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + buf.tobytes() + b'\r\n')


@app.route('/')
def index():
    return '''<html><head><title>G1 Vision (ROS2)</title>
    <style>body{background:#111;display:flex;align-items:center;justify-content:center;
    height:100vh;margin:0;flex-direction:column;gap:12px;}
    h1{color:white;font-family:monospace;}img{border:2px solid #444;max-width:48%;}
    .row{display:flex;gap:12px;}</style></head>
    <body><h1>Unitree G1 — vision (ROS2)</h1>
    <div class="row"><img src="/stream"><img src="/stream/realsense"></div>
    </body></html>'''


@app.route('/stream')
def stream_ugreen():
    return Response(_gen(lambda: _node.snapshot()[0]),
                     mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/stream/realsense')
def stream_realsense():
    return Response(_gen(lambda: _node.snapshot()[1]),
                     mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/detections')
def detections():
    return {'objects': _node.snapshot()[2]}


def _spin_ros():
    global _node
    rclpy.init()
    _node = VisionHttpBridgeNode()
    rclpy.spin(_node)


def main():
    t = threading.Thread(target=_spin_ros, daemon=True)
    t.start()
    while _node is None:
        time.sleep(0.05)
    app.run(host='0.0.0.0', port=HTTP_PORT, threaded=True)


if __name__ == '__main__':
    main()
