"""
robot/hand_idle.py -- Meme API qu'avant (start/stop), mais ne possede plus
de connexion Modbus directe vers les mains : delegue a g1_hands via
robot/ros_bridge.py, qui est desormais l'UNIQUE proprietaire des mains
(partage avec l'app tablette Flutter -- c'etait le point de conflit le
plus risque : 30Hz d'ecriture continue en idle contre les lectures/
ecritures ponctuelles de l'autre app sur les memes IP Modbus).

Toute la logique d'animation (respiration, bruit organique, synergie
inter-doigts) a ete portee telle quelle dans g1_hands/hands_node.py --
zero changement de comportement visuel, juste un changement de
proprietaire du canal Modbus.
"""
from robot import ros_bridge


def start():
    """Demarre (ou reprend) le mouvement naturel des mains. Sur d'appeler
    plusieurs fois. Non bloquant pour l'agent si g1_hands est indisponible
    (log + continue sans -- meme philosophie que l'ancienne version)."""
    success, status = ros_bridge.set_hand_idle(True)
    if not success:
        print(f'[HAND_IDLE] Impossible de démarrer l\'idle : {status}')


def stop():
    """Arrête le mouvement naturel — à appeler avant un geste précis des
    doigts (ex: le module RPS qui pilote les mains via rps_hand.py)."""
    success, status = ros_bridge.set_hand_idle(False)
    if not success:
        print(f'[HAND_IDLE] Impossible d\'arrêter l\'idle : {status}')
