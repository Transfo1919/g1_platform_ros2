"""
robot/gestures.py -- Meme signature qu'avant (execute_gesture, relacher_bras,
ACTION_MAP), mais ne possede plus de G1ArmActionClient : delegue a
g1_driver via robot/ros_bridge.py, partage avec l'app tablette Flutter.

La pause/reprise de hand_idle pendant le geste (l'ancien hand_idle.stop()/
start() ici) est desormais geree cote g1_driver (voir _set_hand_idle dans
driver_node.py) -- ce fichier n'a plus besoin d'importer hand_idle du tout.
"""
from robot import ros_bridge

ACTION_MAP = {
    'saluer':            25,
    'serrer_main':       27,
    'tope_la':            18,
    'calin':              19,
    'grande_salutation':  26,
    'applaudir':          17,
    'bisou_gauche':       12,
    'bisou_droit':        13,
    'bisou_deux_mains':   11,
    'coeur':              20,
    'coeur_droit':        21,
    'mains_levees':       15,
    'main_droite_levee':  23,
    'rayons_x':           24,
    'refus':              22,
}


def relacher_bras():
    ros_bridge.release_arm_gesture()


def execute_gesture(geste: str):
    """Bloquant, comme avant (appele via threading.Thread par
    tools/gesture_tool.py -- fire-and-forget du point de vue de l'appelant,
    mais cette fonction elle-meme attend la fin du geste)."""
    geste = geste.lower().strip()
    if geste not in ACTION_MAP:
        print(f'[GESTE] Inconnu : {geste}')
        return

    # Meme garde-fou qu'avant : jamais un geste haut niveau pendant qu'un
    # arm_sdk local (RPS, pointage) tient une pose. Concerne uniquement
    # ce process (arm_sdk.py n'est pas partage avec l'app tablette), donc
    # reste une verification locale, pas un appel ROS2.
    import robot.arm_sdk as arm_sdk
    if arm_sdk.is_holding():
        print(f'[GESTE] {geste} ignoré — arm_sdk tient une pose (jeu en cours)')
        return

    print(f'[GESTE] {geste} → g1_driver (ROS2)')
    success, status = ros_bridge.execute_arm_gesture(geste)
    print(f'[GESTE] {geste} → {status} (success={success})')
