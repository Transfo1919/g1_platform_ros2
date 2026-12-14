import sys
sys.path.insert(0, '/home/unitree/unitree_sdk2_python')

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
from config import ROBOT_INTERFACE, ROBOT_NETWORK_ID, ROBOT_VOLUME
from robot import ros_bridge

_audio_client = None


def init():
    """Initialise l'AudioClient local (haut-parleur/TTS -- rien d'autre ne
    le touche, aucun risque de conflit, reste en SDK direct) ET le pont
    ROS2 vers g1_driver/g1_hands pour tout ce qui est bras/mains --
    partage avec l'app tablette Flutter, voir robot/ros_bridge.py."""
    global _audio_client
    print(f'[HARDWARE] Init réseau {ROBOT_INTERFACE}...')
    ChannelFactoryInitialize(ROBOT_NETWORK_ID, ROBOT_INTERFACE)

    _audio_client = AudioClient()
    _audio_client.SetTimeout(10.0)
    _audio_client.Init()
    _audio_client.SetVolume(ROBOT_VOLUME)

    ros_bridge.init()

    print('[HARDWARE] OK (audio local + pont ROS2 bras/mains)')


def get_audio_client():
    return _audio_client


def get_arm_client():
    """SUPPRIMÉ intentionnellement : plus aucun code de l'agent ne doit
    posséder son propre G1ArmActionClient -- g1_driver (ROS2) est
    désormais le seul propriétaire, partagé avec l'app tablette. Utilise
    robot.ros_bridge.execute_arm_gesture() / .execute_action_raw() à la
    place. Cette fonction est gardée en stub pour faire échouer vite tout
    appelant non migré, plutôt que silencieusement retourner None."""
    raise RuntimeError(
        "hardware.get_arm_client() n'existe plus -- utilise robot.ros_bridge "
        "(execute_arm_gesture / execute_action_raw). Voir g1_platform_ros2/README.md."
    )
