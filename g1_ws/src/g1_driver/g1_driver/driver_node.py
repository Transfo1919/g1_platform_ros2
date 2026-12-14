"""
driver_node.py -- Noeud pilote persistant du G1.

Remplace walk_control.py / sdk_actions.py / arm_action_gestures.py, qui
etaient jusqu'ici relances en sous-processus a chaque commande (chaque
lancement refaisait ChannelFactoryInitialize a froid). Ici : une seule
initialisation du SDK au demarrage du noeud, puis les commandes arrivent
par topic/service/action ROS2 standard, avec le meme comportement metier
qu'avant (memes methodes LocoClient, mememes limites de vitesse, meme
sequence ExecuteAction -> RESET_CODE).

Topics/services/actions exposes :
  - sub  /g1/cmd_vel        (geometry_msgs/Twist)   -> LocoClient.Move()
  - srv  /g1/sdk_action     (g1_msgs/SdkAction)      -> actions predefinies
  - action /g1/arm_gesture  (g1_msgs/ArmGesture)     -> ExecuteAction(code)
  - action /g1/play_gesture (g1_msgs/PlayGesture)    -> lance play_motion.py
                                                          (pipeline TWIST2
                                                          externe, inchange)
  - srv  /g1/emergency_stop (g1_msgs/EmergencyStop)  -> coupe tout, immediat

Parametres :
  - network_interface (str, defaut "eth0")
  - max_vx / max_vy / max_vyaw (float) -- memes valeurs de securite basses
    que walk_control.py, MODIFIABLES SANS TOUCHER AU CODE via un fichier de
    parametres ou --ros-args -p max_vx:=0.6
  - python_bin (str, defaut "python3.8") -- interpreteur pour play_motion.py,
    qui reste un sous-processus car son pipeline (unitree_lerobot / TWIST2)
    est externe a ce refactor et non reecrit ici.
  - gestures_root (str) -- meme role que G1_GESTURES_ROOT avant.
"""
import asyncio
import os
import signal
import threading
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist

from g1_msgs.action import PlayGesture, ArmGesture
from g1_msgs.srv import SdkAction, EmergencyStop, SetHandIdle, ArmExecuteActionRaw

# Reprises telles quelles de sdk_actions.py -- aucune valeur inventee.
SDK_ACTIONS = {
    "damp": ("Damp", ()),
    "squat_to_standup": ("Squat2StandUp", ()),
    "standup_to_squat": ("StandUp2Squat", ()),
    "low_stand": ("LowStand", ()),
    "high_stand": ("HighStand", ()),
    "zero_torque": ("ZeroTorque", ()),
    "wave_hand": ("WaveHand", ()),
    "wave_hand_turn": ("WaveHand", (True,)),
    "shake_hand": ("ShakeHand", ()),
    "lie_to_standup": ("Lie2StandUp", ()),
}

# Reprises telles quelles de arm_action_gestures.py.
ARM_ACTION_MAP = {
    'saluer': 25, 'serrer_main': 27, 'tope_la': 18, 'calin': 19,
    'grande_salutation': 26, 'applaudir': 17, 'bisou_gauche': 12,
    'bisou_droit': 13, 'bisou_deux_mains': 11, 'coeur': 20,
    'coeur_droit': 21, 'mains_levees': 15, 'main_droite_levee': 23,
    'rayons_x': 24, 'refus': 22,
}
ARM_RESET_CODE = 99


class G1DriverNode(Node):

    def __init__(self):
        super().__init__('g1_driver_node')

        self.declare_parameter('network_interface', 'eth0')
        self.declare_parameter('max_vx', 0.3)
        self.declare_parameter('max_vy', 0.2)
        self.declare_parameter('max_vyaw', 0.3)
        self.declare_parameter('python_bin', 'python3.8')
        self.declare_parameter('gestures_root', '/home/unitree/g1_motions_validated')

        iface = self.get_parameter('network_interface').value
        self.get_logger().info(f'Initialisation SDK G1 sur interface {iface} (une seule fois)...')

        # --- SDK, initialise UNE FOIS pour toute la duree de vie du noeud ---
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient

        ChannelFactoryInitialize(0, iface)
        self._loco = LocoClient()
        self._loco.SetTimeout(10.0)
        self._loco.Init()

        self._arm = G1ArmActionClient()
        self._arm.SetTimeout(10.0)
        self._arm.Init()

        self.get_logger().info('SDK G1 initialise, LocoClient + G1ArmActionClient prets.')

        cb = ReentrantCallbackGroup()

        # cmd_vel -- meme clamp que walk_control.py, applique en continu
        self._cmd_vel_sub = self.create_subscription(
            Twist, '/g1/cmd_vel', self._on_cmd_vel, 10, callback_group=cb)

        # actions SDK ponctuelles
        self._sdk_srv = self.create_service(
            SdkAction, '/g1/sdk_action', self._on_sdk_action, callback_group=cb)

        # arret d'urgence
        self._estop_srv = self.create_service(
            EmergencyStop, '/g1/emergency_stop', self._on_emergency_stop, callback_group=cb)

        # gestes bras -- action ROS2 = annulation native, plus besoin de
        # gerer SIGINT/RELEASE_SENTINEL a la main
        self._arm_gesture_lock = threading.Lock()
        self._arm_action_server = ActionServer(
            self, ArmGesture, '/g1/arm_gesture',
            execute_callback=self._execute_arm_gesture,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )
        self._release_arm_gesture = threading.Event()

        # rejeu de geste .pkl -- garde le pipeline TWIST2 externe
        # (play_motion.py) en sous-processus, mais pilote desormais via une
        # action ROS2 (cancel natif au lieu de SIGINT manuel + lock ad hoc)
        self._play_lock = threading.Lock()
        self._current_play_proc: Optional[object] = None
        self._play_action_server = ActionServer(
            self, PlayGesture, '/g1/play_gesture',
            execute_callback=self._execute_play_gesture,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=cb,
        )

        self._current_sdk_action_in_progress = False

        # Client vers g1_hands : les gestes bras (ExecuteAction) pilotent
        # aussi les mains sur certains presets (bisou, coeur...) -- il faut
        # mettre en pause l'animation idle des mains le temps du geste,
        # exactement comme le faisait l'ancien robot/gestures.py de
        # l'agent CDG (hand_idle.stop()/start() autour d'ExecuteAction).
        # Appel fire-and-forget : si g1_hands n'est pas lance, on ne doit
        # jamais bloquer un geste bras pour autant.
        self._hand_idle_cli = self.create_client(SetHandIdle, '/g1/hand_idle/enable')

        # Passerelle brute pour les sequences interactives qui ne rentrent
        # pas dans le moule "geste nomme avec reset automatique" (ex:
        # robot/shake_hand.py de l'agent CDG : boucle pilotee par un
        # capteur de force, ExecuteAction(27) puis ExecuteAction(99) a un
        # moment decide par la boucle appelante, pas par ce noeud). Protege
        # par le meme verrou que les gestes nommes pour ne jamais entrer en
        # collision avec un /g1/arm_gesture concurrent.
        self._raw_action_srv = self.create_service(
            ArmExecuteActionRaw, '/g1/arm_execute_action_raw',
            self._on_raw_action, callback_group=cb)

    def _on_raw_action(self, request, response):
        if not self._arm_gesture_lock.acquire(blocking=False):
            response.success = False
            response.status = 'refuse : un geste bras est deja en cours'
            return response
        try:
            self._arm.ExecuteAction(request.code)
            response.success = True
            response.status = f'code {request.code} envoye'
        except Exception as e:
            response.success = False
            response.status = f'erreur : {e}'
        finally:
            self._arm_gesture_lock.release()
        return response

    def _set_hand_idle(self, enable: bool):
        if not self._hand_idle_cli.service_is_ready():
            return  # g1_hands absent ou pas encore pret -- on ne bloque pas
        req = SetHandIdle.Request()
        req.enable = enable
        self._hand_idle_cli.call_async(req)  # fire-and-forget, pas d'attente

    # ------------------------------------------------------------------
    # cmd_vel
    # ------------------------------------------------------------------
    def _on_cmd_vel(self, msg: Twist):
        max_vx = self.get_parameter('max_vx').value
        max_vy = self.get_parameter('max_vy').value
        max_vyaw = self.get_parameter('max_vyaw').value

        vx = _clamp(msg.linear.x, -1.0, 1.0) * max_vx
        vy = _clamp(msg.linear.y, -1.0, 1.0) * max_vy
        vyaw = _clamp(msg.angular.z, -1.0, 1.0) * max_vyaw
        try:
            self._loco.Move(vx, vy, vyaw)
        except Exception as e:
            self.get_logger().error(f'LocoClient.Move a echoue : {e}')

    # ------------------------------------------------------------------
    # actions SDK ponctuelles (damp, stand up/down, wave, shake...)
    # ------------------------------------------------------------------
    def _on_sdk_action(self, request, response):
        import time
        action = request.action
        if action not in SDK_ACTIONS:
            response.success = False
            response.status = f'action inconnue: {action}'
            return response

        method_name, call_args = SDK_ACTIONS[action]
        method = getattr(self._loco, method_name)
        self._current_sdk_action_in_progress = True
        try:
            if action == 'shake_hand':
                # meme sequence que sdk_actions.py : deux appels, 3s d'ecart
                method(*call_args)
                time.sleep(3)
                method(*call_args)
            else:
                method(*call_args)
            response.success = True
            response.status = f'{action} -> {method_name}{call_args} envoye'
        except Exception as e:
            response.success = False
            response.status = f'erreur : {e}'
        finally:
            self._current_sdk_action_in_progress = False
        return response

    # ------------------------------------------------------------------
    # geste bras haut niveau (action ROS2 : goal / feedback / cancel)
    # ------------------------------------------------------------------
    def _execute_arm_gesture(self, goal_handle):
        import time
        name = goal_handle.request.name
        result = ArmGesture.Result()

        if name not in ARM_ACTION_MAP:
            result.success = False
            result.status = f'geste inconnu: {name}'
            goal_handle.abort()
            return result

        if not self._arm_gesture_lock.acquire(blocking=False):
            result.success = False
            result.status = 'refuse : un geste bras est deja en cours'
            goal_handle.abort()
            return result

        code = ARM_ACTION_MAP[name]
        self._release_arm_gesture.clear()
        self._set_hand_idle(False)
        try:
            goal_handle.publish_feedback(ArmGesture.Feedback(status='en cours'))
            self._arm.ExecuteAction(code)

            if name == 'mains_levees':
                # geste interactif : attend /g1/arm_gesture cancel (Flutter
                # envoie l'equivalent de release_arm_gesture) ou 60s max --
                # remplace le fichier sentinelle /tmp par un threading.Event
                waited = 0.0
                while waited < 60.0:
                    if goal_handle.is_cancel_requested:
                        break
                    if self._release_arm_gesture.wait(timeout=0.2):
                        break
                    waited += 0.2
            else:
                time.sleep(2)

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.success = True
                result.status = 'annule (relache proprement)'
            else:
                goal_handle.succeed()
                result.success = True
                result.status = 'termine'
        except Exception as e:
            result.success = False
            result.status = f'erreur : {e}'
            goal_handle.abort()
        finally:
            # TOUJOURS reset -- meme garde-fou que arm_action_gestures.py :
            # sinon le bras reste fige dans la pose du geste.
            try:
                self._arm.ExecuteAction(ARM_RESET_CODE)
            except Exception as e:
                self.get_logger().error(f'echec du reset bras final : {e}')
            self._set_hand_idle(True)
            self._arm_gesture_lock.release()
        return result

    def request_arm_gesture_release(self):
        """Appele par le pont FastAPI a la reception de l'ancien message
        WS 'release_arm_gesture' -- debloque mains_levees immediatement."""
        self._release_arm_gesture.set()

    # ------------------------------------------------------------------
    # rejeu de geste .pkl -- pipeline TWIST2 externe (play_motion.py)
    # ------------------------------------------------------------------
    def _execute_play_gesture(self, goal_handle):
        import subprocess
        req = goal_handle.request
        result = PlayGesture.Result()

        if not self._play_lock.acquire(blocking=False):
            result.success = False
            result.status = 'refuse : un mouvement est deja en cours sur le robot'
            goal_handle.abort()
            return result

        gestures_root = self.get_parameter('gestures_root').value
        python_bin = self.get_parameter('python_bin').value

        status_label = 'en cours (jambes ON - robot suspendu requis)' if req.jambes_on else 'en cours'
        goal_handle.publish_feedback(PlayGesture.Feedback(status=status_label))

        # meme raison que pour _execute_arm_gesture : le pipeline TWIST2
        # peut piloter les mains sur certains .pkl -- pause de l'idle
        self._set_hand_idle(False)

        cmd = [python_bin, 'play_motion.py', req.gesture_id]
        if req.jambes_on:
            cmd += ['--jambes=on', '--confirme-suspendu']

        try:
            proc = subprocess.Popen(
                cmd, cwd=gestures_root,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            self._current_play_proc = proc

            while proc.poll() is None:
                if goal_handle.is_cancel_requested:
                    # meme chemin de secours que _handle_command avant :
                    # SIGINT d'abord (play_motion.py fait release_arms() sur
                    # Ctrl-C), SIGKILL seulement si ca ne repond pas
                    proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=8.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                    goal_handle.canceled()
                    result.success = True
                    result.status = 'arrete (annule)'
                    self._current_play_proc = None
                    self._play_lock.release()
                    return result
                import time
                time.sleep(0.1)

            out = proc.stdout.read() if proc.stdout else b''
            self._current_play_proc = None
            if proc.returncode == 0:
                status = 'termine'
            else:
                status = f'erreur (code {proc.returncode})'
            goal_handle.succeed()
            result.success = proc.returncode == 0
            result.status = status
            result.output_tail = out.decode(errors='replace')[-2000:]
        except Exception as e:
            result.success = False
            result.status = f'erreur : {e}'
            goal_handle.abort()
        finally:
            self._set_hand_idle(True)
            if self._play_lock.locked():
                self._play_lock.release()
        return result

    # ------------------------------------------------------------------
    # arret d'urgence -- immediat, ne passe pas derriere les locks
    # ------------------------------------------------------------------
    def _on_emergency_stop(self, request, response):
        response.stopped_play_motion = False
        response.stopped_walk = False
        response.stopped_arm_gesture = False
        response.stopped_sdk_action = False
        response.hand_gesture_note = ''

        # marche : commande d'arret directe, priorite absolue
        try:
            self._loco.Move(0.0, 0.0, 0.0)
            response.stopped_walk = True
        except Exception as e:
            self.get_logger().error(f'echec Move(0,0,0) pendant emergency_stop : {e}')

        if self._current_play_proc is not None and self._current_play_proc.poll() is None:
            self._current_play_proc.send_signal(signal.SIGINT)
            try:
                self._current_play_proc.wait(timeout=8.0)
                response.stopped_play_motion = True
            except Exception:
                self._current_play_proc.kill()
                response.stopped_play_motion = True

        if self._arm_gesture_lock.locked():
            # debloque mains_levees s'il attendait, le finally du
            # execute_callback enverra quand meme le RESET_CODE
            self._release_arm_gesture.set()
            response.stopped_arm_gesture = True

        response.stopped_sdk_action = not self._current_sdk_action_in_progress

        return response


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def main():
    rclpy.init()
    node = G1DriverNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
