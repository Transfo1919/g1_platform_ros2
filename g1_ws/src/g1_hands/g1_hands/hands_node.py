"""
hands_node.py -- Remplace hands_bridge.py (app tablette) ET
robot/hand_idle.py + robot/hand_control.py (agent vocal CDG).

Les deux projets pilotaient independamment les memes mains Inspire
RH56E2/DFTP via Modbus TCP sur les memes IP (192.168.123.210/211:6000).
Ce noeud devient l'UNIQUE proprietaire de ces connexions Modbus -- plus
aucun autre process ne doit ouvrir ces IP directement.

Topics/service :
  /g1/hand_state/left, /g1/hand_state/right   (g1_msgs/HandState)
  /g1/hand_gesture                              (g1_msgs/HandGesture, service)
  /g1/hand_idle/enable                          (g1_msgs/SetHandIdle, service)
     -- remplace hand_idle.start()/stop() de l'agent CDG : mouvement de
     fond (respiration + bruit organique par doigt) pour eviter l'effet
     "statue" pendant que l'agent ecoute/parle. Se met en pause
     automatiquement pendant un /g1/hand_gesture ET pendant un
     /g1/arm_gesture (voir g1_driver, qui appelle ce service avant/apres
     ExecuteAction -- meme comportement que l'ancien
     hand_idle.stop()/start() autour des gestes bras).
"""
import math
import os
import random
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from g1_msgs.msg import HandState
from g1_msgs.srv import HandGesture, SetHandIdle

_HAND_CONTROL_ORDER = ["pinky", "ring", "middle", "index", "thumb_bend", "thumb_rot"]
_APP_ORDER = ["auriculaire", "annulaire", "majeur", "indexFinger", "pouceFlexion", "pouceRotation"]
_NAME_MAP = {
    "auriculaire": "pinky", "annulaire": "ring", "majeur": "middle",
    "indexFinger": "index", "pouceFlexion": "thumb_bend", "pouceRotation": "thumb_rot",
}
_REORDER = [_HAND_CONTROL_ORDER.index(_NAME_MAP[name]) for name in _APP_ORDER]

# Reprise de robot/hand_idle.py -- parametres de l'animation, inchanges.
IDLE_AMPLITUDE = 300
_IDLE_WEIGHTS = [0.6, 0.8, 1.0, 1.0, 0.4, 0.3]
_IDLE_PHASES = [0.0, 0.4, 0.15, 0.55, 0.8, 0.25]
_SYNERGY_MATRIX = [
    [1.00, 0.00, 0.00, 0.00, 0.00, 0.00],
    [0.20, 1.00, 0.00, 0.00, 0.00, 0.00],
    [0.00, 0.15, 1.00, 0.00, 0.00, 0.00],
    [0.00, 0.00, 0.10, 1.00, 0.00, 0.00],
    [0.00, 0.00, 0.00, 0.00, 1.00, 0.00],
    [0.00, 0.00, 0.00, 0.00, 0.00, 1.00],
]


class _ValueNoise1D:
    """Bruit de valeur continu (facon Perlin 1D) -- identique a
    robot/hand_idle.py, copie telle quelle."""

    def __init__(self, period, rng):
        self._period = period
        self._rng = rng
        self._a = rng.uniform(-1, 1)
        self._b = rng.uniform(-1, 1)
        self._segment = 0

    def sample(self, t):
        phase = t / self._period
        seg = math.floor(phase)
        f = phase - seg
        while seg > self._segment:
            self._a, self._b = self._b, self._rng.uniform(-1, 1)
            self._segment += 1
        smooth_f = f * f * (3 - 2 * f)
        return self._a + (self._b - self._a) * smooth_f


def _apply_synergy(pose):
    coupled = []
    for row in _SYNERGY_MATRIX:
        val = sum(coef * p for coef, p in zip(row, pose))
        coupled.append(max(0, min(1000, round(val))))
    return coupled


def _reorder(values):
    return [values[i] for i in _REORDER]


class G1HandsNode(Node):

    def __init__(self):
        super().__init__('g1_hands_node')
        self.declare_parameter('mains_dir', '/home/unitree/g1_motions_validated/mains')
        self.declare_parameter('poll_hz', 2.0)
        self.declare_parameter('idle_control_hz', 30.0)
        self.declare_parameter('idle_breathing_period', 3.5)
        self.declare_parameter('idle_tremor_amplitude', 6.0)
        self.declare_parameter('idle_tremor_freq', 9.0)

        mains_dir = self.get_parameter('mains_dir').value
        sys.path.insert(0, mains_dir)
        try:
            import hand_control as hc
            self._hc = hc
            self._import_error = None
        except Exception as e:
            self._hc = None
            self._import_error = str(e)
            self.get_logger().error(f'import hand_control impossible : {e}')

        self._left_pub = self.create_publisher(HandState, '/g1/hand_state/left', 10)
        self._right_pub = self.create_publisher(HandState, '/g1/hand_state/right', 10)

        # Verrou UNIQUE partage entre poll (lecture), gestes (ecriture
        # ponctuelle) et idle (ecriture continue) -- ce noeud est
        # desormais le seul a toucher le Modbus des mains, donc c'est ici
        # que se joue toute l'exclusion mutuelle qui manquait avant entre
        # les deux projets.
        self._io_lock = threading.Lock()
        self._hand_r = None
        self._hand_l = None

        cb = ReentrantCallbackGroup()
        self._gesture_srv = self.create_service(
            HandGesture, '/g1/hand_gesture', self._on_hand_gesture, callback_group=cb)
        self._idle_srv = self.create_service(
            SetHandIdle, '/g1/hand_idle/enable', self._on_set_idle, callback_group=cb)

        self._idle_stop_events = {}   # side -> threading.Event
        self._idle_threads = {}       # side -> Thread
        self._idle_wanted = False     # etat logique demande par l'agent

        if self._hc is not None:
            self._connect_hands()
            self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
            self._poll_thread.start()

    # ------------------------------------------------------------------
    def _connect_hands(self):
        hc = self._hc
        self._hand_r = hc.InspireHand("right")
        self._hand_l = hc.InspireHand("left")
        ok_r = self._hand_r.connect()
        ok_l = self._hand_l.connect()
        if not ok_r or not ok_l:
            self.get_logger().error(f'connexion mains echouee (right={ok_r}, left={ok_l})')

    def _read_current(self, hand):
        try:
            return hand._read(self._hc.REG_CURRENT, 6)
        except Exception:
            return [0] * 6

    # ------------------------------------------------------------------
    # Polling etat (inchange, sauf verrou partage avec idle/gestes)
    # ------------------------------------------------------------------
    def _poll_loop(self):
        hc = self._hc
        hz = self.get_parameter('poll_hz').value
        period = 1.0 / hz
        while rclpy.ok():
            for side, hand, pub in (("right", self._hand_r, self._right_pub),
                                     ("left", self._hand_l, self._left_pub)):
                if hand is None:
                    continue
                try:
                    with self._io_lock:
                        pos = hand.read_position()
                        if hc.positions_hors_plage(pos):
                            continue
                        angle = hand.read_angle()
                        force = hand.read_force()
                        temp = hand.read_temperature()
                        errors = hand.read_errors()
                        current = self._read_current(hand)

                    msg = HandState()
                    msg.side = side
                    msg.dof_names = _APP_ORDER
                    msg.angle = [float(angle[i]) for i in _REORDER]
                    msg.force_n = [float(force[i]) / 1000.0 * 9.81 for i in _REORDER]
                    msg.current_ma = [float(current[i]) for i in _REORDER]
                    msg.temp_c = [float(temp[i]) for i in _REORDER]
                    msg.error_code = [int(errors[i]) for i in _REORDER]
                    pub.publish(msg)
                except Exception as e:
                    self.get_logger().error(f'lecture main {side} : {e}')
            time.sleep(period)

    # ------------------------------------------------------------------
    # Geste discret (main.py app tablette + agent vocal)
    # ------------------------------------------------------------------
    def _on_hand_gesture(self, request, response):
        hc = self._hc
        if hc is None:
            response.status = 'erreur'
            response.detail = self._import_error or 'hand_control non charge'
            return response

        # Pause l'idle le temps du geste (meme role que hand_idle.stop()
        # avant un geste precis dans l'ancien robot/gestures.py), reprise
        # automatique a la fin si elle etait active.
        was_idle = self._pause_idle_for_gesture()
        try:
            name = request.name
            side = request.side or None
            with self._io_lock:
                if side is None:
                    hc.appliquer_geste(name)
                    response.status = 'termine'
                    response.detail = f'{name} (deux mains)'
                    return response

                gestes = hc.charger_gestes()
                if name not in gestes:
                    response.status = 'erreur'
                    response.detail = f'geste inconnu: {name}'
                    return response
                if side not in gestes[name]:
                    response.status = 'erreur'
                    response.detail = f"pas de pose '{side}' enregistree pour {name}"
                    return response

                cible = gestes[name][side]
                hand = self._hand_r if side == 'right' else self._hand_l
                hand.set_force([hc.FORCE_RIGIDE] * 6)
                hand.set_speed([hc.SPEED_RIGIDE] * 6)
                etape1, _sens = hc.sequencer(hand.read_position(), cible)
                hand.set_positions(etape1)
                time.sleep(2.0)
                hand.set_positions(cible)
            response.status = 'termine'
            response.detail = f'{name} ({side})'
        except Exception as e:
            response.status = 'erreur'
            response.detail = str(e)
        finally:
            if was_idle:
                self._start_idle()
        return response

    # ------------------------------------------------------------------
    # Animation idle -- remplace robot/hand_idle.py
    # ------------------------------------------------------------------
    def _on_set_idle(self, request, response):
        self._idle_wanted = bool(request.enable)
        if request.enable:
            ok = self._start_idle()
        else:
            self._stop_idle()
            ok = True
        response.success = ok
        response.status = 'active' if (request.enable and ok) else \
            ('desactivee' if not request.enable else 'echec (mains injoignables ?)')
        return response

    def _pause_idle_for_gesture(self) -> bool:
        """Stoppe l'idle sans changer l'intention logique (self._idle_wanted).
        Retourne True si elle etait active (pour la reprendre apres)."""
        was_active = bool(self._idle_threads)
        self._stop_idle()
        return was_active and self._idle_wanted

    def _start_idle(self) -> bool:
        if self._hc is None or self._hand_r is None or self._hand_l is None:
            return False
        if self._idle_threads:
            return True  # deja actif
        hz = self.get_parameter('idle_control_hz').value
        breathing = self.get_parameter('idle_breathing_period').value
        tremor_amp = self.get_parameter('idle_tremor_amplitude').value
        tremor_freq = self.get_parameter('idle_tremor_freq').value

        started_any = False
        for side, hand in (('right', self._hand_r), ('left', self._hand_l)):
            with self._io_lock:
                base_pose = hand.read_position()
            if base_pose is None:
                self.get_logger().warn(f'idle : lecture position {side} impossible, main ignoree')
                continue
            ev = threading.Event()
            t = threading.Thread(
                target=self._idle_loop, args=(side, hand, base_pose, hz, breathing, tremor_amp, tremor_freq, ev),
                daemon=True)
            self._idle_stop_events[side] = ev
            self._idle_threads[side] = t
            t.start()
            started_any = True
        return started_any

    def _stop_idle(self):
        for ev in self._idle_stop_events.values():
            ev.set()
        for t in self._idle_threads.values():
            t.join(timeout=2.0)
        self._idle_stop_events.clear()
        self._idle_threads.clear()

    def _idle_loop(self, side, hand, base_pose, hz, breathing_period, tremor_amplitude, tremor_freq, stop_event):
        dt = 1.0 / hz
        t0 = time.perf_counter()
        rng = random.Random()
        noise = [_ValueNoise1D(period=0.6 + 0.15 * i, rng=rng) for i in range(6)]
        tremor_phase = [rng.uniform(0, 2 * math.pi) for _ in range(6)]

        while not stop_event.is_set():
            elapsed = time.perf_counter() - t0
            pose = []
            for i, (b, w, phase) in enumerate(zip(base_pose, _IDLE_WEIGHTS, _IDLE_PHASES)):
                br = IDLE_AMPLITUDE * 0.5 * w * math.sin(2 * math.pi * (elapsed / breathing_period + phase))
                wander = noise[i].sample(elapsed) * IDLE_AMPLITUDE * 0.3 * w
                tremor = tremor_amplitude * w * math.sin(2 * math.pi * tremor_freq * elapsed + tremor_phase[i])
                pose.append(max(0, min(1000, round(b + br + wander + tremor))))
            pose = _apply_synergy(pose)

            try:
                with self._io_lock:
                    hand.set_positions(pose)
            except Exception as e:
                self.get_logger().error(f'idle {side} : {e}')

            step = int((time.perf_counter() - t0) / dt) + 1
            next_tick = t0 + step * dt
            sleep_time = next_tick - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)


def main():
    rclpy.init()
    node = G1HandsNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
