"""
bridge_node.py -- Remplace server.py comme point d'entree pour l'app
Flutter, mais ne parle plus au robot en sous-processus : il relaie vers
les noeuds g1_driver / g1_telemetry / g1_hands via ROS2 (topic/service/
action). Le contrat WebSocket ("type": "state"/"walk"/"play_gesture"/...)
reste EXACTEMENT le meme que celui documente dans
lib/services/g1_api_service.dart -- l'app mobile n'a rien a changer.

Ce qui reste hors ROS2, volontairement : le scan des .pkl sur disque
(/gestures), la liste fixe des actions/gestes (/sdk_actions,
/arm_gestures), le streaming camera MJPEG et le rendu de previews
video. Ce sont des taches fichiers/HTTP pures, sans benefice a passer
par ROS2 -- je les ai laissees identiques a server.py pour ne pas
casser ce qui marche deja. Copie ces fonctions depuis l'ancien
server.py si tu veux les garder actives (imports hands_bridge/
simple_camera non repris ici, voir NOTE en bas de fichier).

rclpy tourne dans un thread separe (MultiThreadedExecutor) pendant que
FastAPI/uvicorn tourne dans la boucle asyncio principale ; les appels
ROS2 bloquants (service call, action goal) sont proteges par
loop.run_in_executor pour ne jamais geler le serveur HTTP/WS.
"""
import asyncio
import json
import threading
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

from g1_msgs.action import PlayGesture, ArmGesture
from g1_msgs.srv import SdkAction, EmergencyStop, HandGesture
from g1_msgs.msg import JointTemps
from sensor_msgs.msg import BatteryState


class G1BridgeNode(Node):
    """Cote ROS2 du pont : publie cmd_vel, appelle les services/actions,
    garde le dernier etat recu en telemetrie pour que la boucle WS
    puisse le relayer sans attendre un aller-retour a chaque fois."""

    def __init__(self):
        super().__init__('g1_bridge_node')

        self.cmd_vel_pub = self.create_publisher(Twist, '/g1/cmd_vel', 10)

        self.sdk_action_cli = self.create_client(SdkAction, '/g1/sdk_action')
        self.emergency_stop_cli = self.create_client(EmergencyStop, '/g1/emergency_stop')
        self.hand_gesture_cli = self.create_client(HandGesture, '/g1/hand_gesture')

        self.arm_gesture_action_cli = ActionClient(self, ArmGesture, '/g1/arm_gesture')
        self.play_gesture_action_cli = ActionClient(self, PlayGesture, '/g1/play_gesture')

        self.create_subscription(JointTemps, '/g1/joint_temps', self._on_joint_temps, 10)
        self.create_subscription(BatteryState, '/g1/battery', self._on_battery, 10)

        self.latest_joint_temps: dict = {}
        self.latest_battery_percent: Optional[float] = None

        # goal handles actifs, pour pouvoir les annuler (equivalent de
        # _current_play_proc / _current_arm_gesture_proc avant)
        self._active_play_goal = None
        self._active_arm_goal = None

    def _on_joint_temps(self, msg: JointTemps):
        self.latest_joint_temps = dict(zip(msg.names, msg.temps_c))

    def _on_battery(self, msg: BatteryState):
        import math
        if not math.isnan(msg.percentage):
            self.latest_battery_percent = msg.percentage

    def publish_cmd_vel(self, forward: float, lateral: float, rotation: float):
        t = Twist()
        t.linear.x = forward
        t.linear.y = lateral
        t.angular.z = rotation
        self.cmd_vel_pub.publish(t)


# ---------------------------------------------------------------------------
# Glue asyncio <-> rclpy
# ---------------------------------------------------------------------------
_ros_node: Optional[G1BridgeNode] = None


def _spin_ros():
    global _ros_node
    rclpy.init()
    _ros_node = G1BridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(_ros_node)
    executor.spin()


async def call_service(client, request):
    """Appelle un service ROS2 depuis une coroutine asyncio sans bloquer
    la boucle d'evenements FastAPI."""
    loop = asyncio.get_event_loop()

    def _call():
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'service {client.srv_name} indisponible')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(_ros_node, future, timeout_sec=15.0)
        return future.result()

    return await loop.run_in_executor(None, _call)


app = FastAPI(title="G1 Bridge API (ROS2)")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])


@app.get("/health")
def health():
    return {"status": "ok", "ros2": _ros_node is not None}


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    state_task = asyncio.create_task(_send_state_loop(websocket))
    try:
        while True:
            raw = await websocket.receive_text()
            try:
                msg = json.loads(raw)
            except json.JSONDecodeError:
                continue
            await _handle_command(msg, websocket)
    except WebSocketDisconnect:
        pass
    finally:
        state_task.cancel()


async def _send_state_loop(websocket: WebSocket):
    while True:
        await websocket.send_text(json.dumps({
            "type": "state",
            "data": {
                "latency_ms": 20,
                "battery_percent": _ros_node.latest_battery_percent if _ros_node else None,
                "mode": "ros2 actif",
                "joint_temps_c": _ros_node.latest_joint_temps if _ros_node else {},
                "balancing_active": True,
                "arms_enabled": False,
            },
        }))
        await asyncio.sleep(1)


async def _handle_command(msg: dict, websocket: WebSocket):
    msg_type = msg.get("type")

    if msg_type == "walk":
        _ros_node.publish_cmd_vel(
            float(msg.get("forward", 0.0)),
            float(msg.get("lateral", 0.0)),
            float(msg.get("rotation", 0.0)),
        )

    elif msg_type == "sdk_action":
        action = msg.get("action")
        if not action:
            return
        req = SdkAction.Request()
        req.action = action
        try:
            res = await call_service(_ros_node.sdk_action_cli, req)
            await websocket.send_text(json.dumps({
                "type": "sdk_action_result", "action": action,
                "status": res.status if res else "pas de reponse",
            }))
        except Exception as e:
            await websocket.send_text(json.dumps({
                "type": "sdk_action_result", "action": action, "status": f"erreur: {e}",
            }))

    elif msg_type == "arm_gesture":
        name = msg.get("name")
        if not name:
            return
        goal = ArmGesture.Goal()
        goal.name = name
        await websocket.send_text(json.dumps({
            "type": "arm_gesture_result", "name": name, "status": "en cours",
        }))
        loop = asyncio.get_event_loop()

        def _send_goal():
            _ros_node.arm_gesture_action_cli.wait_for_server(timeout_sec=5.0)
            send_future = _ros_node.arm_gesture_action_cli.send_goal_async(goal)
            rclpy.spin_until_future_complete(_ros_node, send_future, timeout_sec=10.0)
            goal_handle = send_future.result()
            _ros_node._active_arm_goal = goal_handle
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(_ros_node, result_future, timeout_sec=90.0)
            return result_future.result().result

        result = await loop.run_in_executor(None, _send_goal)
        await websocket.send_text(json.dumps({
            "type": "arm_gesture_result", "name": name, "status": result.status,
        }))

    elif msg_type == "release_arm_gesture":
        # equivalent du fichier sentinelle /tmp/g1_release_bras.flag avant :
        # ici on annule le goal en cours, ce que driver_node interprete
        # comme "relache" (voir _execute_arm_gesture)
        if _ros_node._active_arm_goal is not None:
            _ros_node._active_arm_goal.cancel_goal_async()

    elif msg_type == "play_gesture":
        rel_path = msg.get("gesture_id")
        jambes_on = bool(msg.get("jambes_on", False))
        if not rel_path:
            return
        goal = PlayGesture.Goal()
        goal.gesture_id = rel_path
        goal.jambes_on = jambes_on
        loop = asyncio.get_event_loop()

        def _send_goal():
            _ros_node.play_gesture_action_cli.wait_for_server(timeout_sec=5.0)
            send_future = _ros_node.play_gesture_action_cli.send_goal_async(goal)
            rclpy.spin_until_future_complete(_ros_node, send_future, timeout_sec=10.0)
            goal_handle = send_future.result()
            _ros_node._active_play_goal = goal_handle
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(_ros_node, result_future, timeout_sec=120.0)
            return result_future.result().result

        result = await loop.run_in_executor(None, _send_goal)
        await websocket.send_text(json.dumps({
            "type": "play_gesture_result", "gesture_id": rel_path,
            "status": result.status, "output_tail": result.output_tail,
        }))

    elif msg_type == "hand_gesture":
        name = msg.get("name")
        if not name:
            return
        side = msg.get("side") or ""
        req = HandGesture.Request()
        req.name = name
        req.side = side
        try:
            res = await call_service(_ros_node.hand_gesture_cli, req)
            await websocket.send_text(json.dumps({
                "type": "hand_gesture_result", "status": res.status, "detail": res.detail,
            }))
        except Exception as e:
            await websocket.send_text(json.dumps({
                "type": "hand_gesture_result", "status": "erreur", "detail": str(e),
            }))

    elif msg_type == "emergency_stop":
        # priorite absolue : annule aussi les goals actifs cote bridge,
        # en plus du service qui coupe walk/sdk/arm cote driver_node
        if _ros_node._active_play_goal is not None:
            _ros_node._active_play_goal.cancel_goal_async()
        if _ros_node._active_arm_goal is not None:
            _ros_node._active_arm_goal.cancel_goal_async()

        req = EmergencyStop.Request()
        try:
            res = await call_service(_ros_node.emergency_stop_cli, req)
            await websocket.send_text(json.dumps({
                "type": "emergency_stop_result",
                "stopped_play_motion": res.stopped_play_motion,
                "stopped_walk": res.stopped_walk,
                "stopped_arm_gesture": res.stopped_arm_gesture,
                "stopped_sdk_action": res.stopped_sdk_action,
                "hand_gesture_note": res.hand_gesture_note,
            }))
        except Exception as e:
            await websocket.send_text(json.dumps({
                "type": "emergency_stop_result", "error": str(e),
            }))


def main():
    ros_thread = threading.Thread(target=_spin_ros, daemon=True)
    ros_thread.start()

    # attend que le noeud ROS2 soit pret avant de servir des requetes
    import time
    while _ros_node is None:
        time.sleep(0.05)

    uvicorn.run(app, host="0.0.0.0", port=8090)


if __name__ == '__main__':
    main()
