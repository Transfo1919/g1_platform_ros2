"""
telemetry_node.py -- Remplace read_state.py.

Meme logique de lecture (rt/lowstate pour les temperatures articulaires,
tentative rt/sportmodestate pour la batterie -- toujours non confirmee
sur ce firmware, cf. commentaire d'origine), mais publie desormais sur
des topics ROS2 standard au lieu d'imprimer du JSON sur stdout pour
qu'un autre process le parse :

  /g1/joint_temps   (g1_msgs/JointTemps)
  /g1/battery       (sensor_msgs/BatteryState)  -- percentage=NaN si
                                                     aucune source n'a
                                                     repondu, comme avant
                                                     (mieux vaut "indisponible"
                                                     qu'un chiffre invente)

A executer avec le meme interpreteur/environnement que l'ancien
read_state.py (python3.8 + unitree_lerobot sur le PYTHONPATH), qui doit
aussi avoir rclpy installe (verifie la compatibilite Python de ta
distribution ROS2 sur le Jetson avant de migrer -- Foxy/Galactic visent
souvent Python 3.8, ce qui devrait correspondre).
"""
import math
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from g1_msgs.msg import JointTemps

sys.path.insert(0, "/home/unitree/unitree_lerobot")

from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402

try:
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import SportModeState_
except ImportError:
    try:
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    except ImportError:
        SportModeState_ = None

JOINT_NAMES = [
    "L_LEG_HIP_PITCH", "L_LEG_HIP_ROLL", "L_LEG_HIP_YAW", "L_LEG_KNEE",
    "L_LEG_ANKLE_PITCH", "L_LEG_ANKLE_ROLL",
    "R_LEG_HIP_PITCH", "R_LEG_HIP_ROLL", "R_LEG_HIP_YAW", "R_LEG_KNEE",
    "R_LEG_ANKLE_PITCH", "R_LEG_ANKLE_ROLL",
    "WAIST_YAW", "WAIST_ROLL", "WAIST_PITCH",
    "L_SHOULDER_PITCH", "L_SHOULDER_ROLL", "L_SHOULDER_YAW", "L_ELBOW",
    "L_WRIST_ROLL", "L_WRIST_PITCH", "L_WRIST_YAW",
    "R_SHOULDER_PITCH", "R_SHOULDER_ROLL", "R_SHOULDER_YAW", "R_ELBOW",
    "R_WRIST_ROLL", "R_WRIST_PITCH", "R_WRIST_YAW",
]


class G1TelemetryNode(Node):

    def __init__(self):
        super().__init__('g1_telemetry_node')
        self.declare_parameter('network_interface', 'eth0')
        self.declare_parameter('rate_hz', 2.0)

        iface = self.get_parameter('network_interface').value
        ChannelFactoryInitialize(0, iface)

        self._joint_pub = self.create_publisher(JointTemps, '/g1/joint_temps', 10)
        self._battery_pub = self.create_publisher(BatteryState, '/g1/battery', 10)

        self._last_battery_percent = None
        self._debug_lowstate_done = False
        self._debug_sport_done = False

        sub = ChannelSubscriber("rt/lowstate", LowState_)
        sub.Init(self._on_lowstate, 10)

        if SportModeState_ is not None:
            try:
                sport_sub = ChannelSubscriber("rt/sportmodestate", SportModeState_)
                sport_sub.Init(self._on_sportmode, 10)
            except Exception as e:
                self.get_logger().warn(f'rt/sportmodestate indisponible : {e}')
        else:
            self.get_logger().warn('SportModeState_ introuvable dans ce SDK.')

    def _on_lowstate(self, msg):
        if not self._debug_lowstate_done:
            self.get_logger().info(
                f'[debug] champs LowState_ disponibles : '
                f'{[f for f in dir(msg) if not f.startswith("_")]}')
            self._debug_lowstate_done = True

        temps = []
        try:
            for i in range(len(JOINT_NAMES)):
                t = msg.motor_state[i].temperature
                temps.append(float(t[0] if isinstance(t, (list, tuple)) else t))
        except Exception as e:
            self.get_logger().error(f'lecture temperatures : {e}')
            return

        out = JointTemps()
        out.header.stamp = self.get_clock().now().to_msg()
        out.names = JOINT_NAMES
        out.temps_c = temps
        self._joint_pub.publish(out)

        # tension brute si presente directement sur LowState_ (documente)
        battery = BatteryState()
        battery.header.stamp = out.header.stamp
        if hasattr(msg, 'power_v'):
            battery.voltage = float(msg.power_v)
        battery.percentage = float(self._last_battery_percent) if self._last_battery_percent is not None else math.nan
        self._battery_pub.publish(battery)

    def _on_sportmode(self, msg):
        if not self._debug_sport_done:
            self.get_logger().info(
                f'[debug] champs SportModeState_ disponibles : '
                f'{[f for f in dir(msg) if not f.startswith("_")]}')
            self._debug_sport_done = True

        for attr in ("bms", "bms_state", "battery", "battery_percent", "soc"):
            if hasattr(msg, attr):
                val = getattr(msg, attr)
                if hasattr(val, 'soc'):
                    self._last_battery_percent = float(val.soc)
                    return
                if isinstance(val, (int, float)):
                    self._last_battery_percent = float(val)
                    return


def main():
    rclpy.init()
    node = G1TelemetryNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
