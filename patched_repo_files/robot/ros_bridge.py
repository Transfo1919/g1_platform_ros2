"""
robot/ros_bridge.py -- Remplace la partie "arm_client" de robot/hardware.py.

L'agent CDG ne possede plus directement le SDK Unitree pour les bras/mains
-- il devient client du meme g1_driver / g1_hands (ROS2) que l'app tablette
Flutter. C'est le point central de l'unification : plus jamais deux
process qui ouvrent independamment G1ArmActionClient ou le Modbus des
mains.

L'AudioClient (TTS/haut-parleur) N'EST PAS concerne : rien d'autre ne le
touche (verifie sur les deux projets), donc robot/hardware.py garde son
AudioClient local en SDK direct -- inutile de le faire passer par ROS2.

API exposee (utilisee par gestures.py / hand_idle.py) :
    ros_bridge.init()                          -- a appeler une fois au demarrage
    ros_bridge.execute_arm_gesture(name) -> (success, status)   -- bloquant
    ros_bridge.release_arm_gesture()                             -- annule le goal actif
    ros_bridge.set_hand_idle(enable) -> (success, status)       -- bloquant
"""
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from g1_msgs.action import ArmGesture
from g1_msgs.srv import SetHandIdle, ArmExecuteActionRaw


class _RosBridgeNode(Node):
    def __init__(self):
        super().__init__('g1_agent_cdg_ros_bridge')
        self.arm_gesture_cli = ActionClient(self, ArmGesture, '/g1/arm_gesture')
        self.hand_idle_cli = self.create_client(SetHandIdle, '/g1/hand_idle/enable')
        self.raw_action_cli = self.create_client(ArmExecuteActionRaw, '/g1/arm_execute_action_raw')
        self.active_goal_handle = None


_node: _RosBridgeNode = None
_thread: threading.Thread = None
_lock = threading.Lock()


def _spin():
    global _node
    rclpy.init(args=None)
    _node = _RosBridgeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(_node)
    executor.spin()


def init():
    """A appeler une fois au demarrage de main.py, apres hardware.init()
    (qui garde la responsabilite de l'AudioClient local)."""
    global _thread
    with _lock:
        if _thread is not None:
            return
        _thread = threading.Thread(target=_spin, daemon=True)
        _thread.start()
        import time
        deadline = time.time() + 10.0
        while _node is None and time.time() < deadline:
            time.sleep(0.05)
        if _node is None:
            raise RuntimeError('ros_bridge : le noeud ROS2 ne demarre pas (10s timeout)')
        print('[ROS_BRIDGE] Connecte au noeud ROS2 g1_agent_cdg_ros_bridge')


def execute_arm_gesture(name: str, timeout_sec: float = 90.0):
    """Bloquant -- meme comportement que l'ancien execute_gesture() :
    envoie le goal, attend le resultat (le reset du bras se fait cote
    g1_driver, comme avant cote arm_action_gestures.py)."""
    if not _node.arm_gesture_cli.wait_for_server(timeout_sec=5.0):
        return False, 'g1_driver indisponible (arm_gesture)'

    goal = ArmGesture.Goal()
    goal.name = name

    done = threading.Event()
    result_holder = {}

    def _on_goal_response(future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            result_holder['status'] = 'refuse par g1_driver'
            result_holder['success'] = False
            done.set()
            return
        _node.active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(_on_result)

    def _on_result(future):
        res = future.result().result
        result_holder['success'] = res.success
        result_holder['status'] = res.status
        _node.active_goal_handle = None
        done.set()

    send_future = _node.arm_gesture_cli.send_goal_async(goal)
    send_future.add_done_callback(_on_goal_response)

    if not done.wait(timeout=timeout_sec):
        return False, 'timeout en attendant la fin du geste'
    return result_holder.get('success', False), result_holder.get('status', 'inconnu')


def release_arm_gesture():
    """Equivalent de l'ancien relacher_bras() -- annule le goal en cours
    (utilise pour debloquer 'mains_levees'). Fire-and-forget comme avant."""
    if _node is not None and _node.active_goal_handle is not None:
        _node.active_goal_handle.cancel_goal_async()


def execute_action_raw(code: int, timeout_sec: float = 10.0):
    """Bloquant -- utilise par robot/shake_hand.py, dont la sequence est
    pilotee par un capteur de force (pas un geste nomme avec reset auto).
    Voir /g1/arm_execute_action_raw cote g1_driver.

    ATTENTION (limite connue, deja documentee dans g1_platform_ros2/README.md) :
    ce service ne tient PAS le verrou entre deux appels successifs (ex:
    l'appel ACTION_SHAKE puis, plus tard, ACTION_RESET) -- un autre geste
    pourrait theoriquement s'intercaler entre les deux. C'etait deja le
    cas dans le code original (aucun verrou n'existait non plus a l'epoque
    entre ces deux appels) : pas une regression, mais toujours a corriger
    si tu migres shake_hand.py vers une vraie action ROS2 a feedback continu.
    """
    if _node is None or not _node.raw_action_cli.wait_for_service(timeout_sec=2.0):
        return False, 'g1_driver indisponible'

    req = ArmExecuteActionRaw.Request()
    req.code = code
    done = threading.Event()
    result_holder = {}

    def _on_response(future):
        res = future.result()
        result_holder['success'] = res.success
        result_holder['status'] = res.status
        done.set()

    future = _node.raw_action_cli.call_async(req)
    future.add_done_callback(_on_response)

    if not done.wait(timeout=timeout_sec):
        return False, 'timeout'
    return result_holder.get('success', False), result_holder.get('status', 'inconnu')


def set_hand_idle(enable: bool, timeout_sec: float = 5.0):
    """Bloquant -- remplace hand_idle.start()/stop()."""
    if _node is None or not _node.hand_idle_cli.wait_for_service(timeout_sec=2.0):
        return False, 'g1_hands indisponible'

    req = SetHandIdle.Request()
    req.enable = enable
    done = threading.Event()
    result_holder = {}

    def _on_response(future):
        res = future.result()
        result_holder['success'] = res.success
        result_holder['status'] = res.status
        done.set()

    future = _node.hand_idle_cli.call_async(req)
    future.add_done_callback(_on_response)

    if not done.wait(timeout=timeout_sec):
        return False, 'timeout'
    return result_holder.get('success', False), result_holder.get('status', 'inconnu')
