# G1 — plateforme matérielle ROS2 unifiée

Ce livrable relie tes **trois** projets G1 (contrôleur Flutter, agent vocal
CDG, et cette migration) autour d'**une seule couche matérielle ROS2**.
C'est la partie "voir grand" : pas juste ajouter ROS2 quelque part, mais
éliminer un risque réel qui existait entre tes deux applications.

## Le problème qu'on a trouvé en creusant

`g1_controller_app` (app tablette) et `g1-agent-CDG` (agent vocal)
pilotent **le même robot physique**, avec des preuves concrètes :

- **Mêmes IP Modbus des mains** (`192.168.123.210`/`.211:6000`) dans
  `robot_backend/hands_bridge.py` (app tablette) ET `robot/hand_control.py`
  + `robot/hand_idle.py` (agent CDG)
- **Mêmes codes `ACTION_MAP`** pour les gestes bras (`saluer: 25`,
  `calin: 19`, etc.) dans `arm_action_gestures.py` (app tablette) ET
  `robot/gestures.py` (agent CDG)

Si les deux tournent en même temps aujourd'hui, rien ne les empêche de se
disputer les mêmes actionneurs. Le cas le plus concret :
`robot/hand_idle.py` de l'agent écrit en continu sur les mains à **30Hz**
(mouvement de respiration) — si l'app tablette lit ou écrit sur les mêmes
registres Modbus au même moment, c'est une vraie source de comportement
erratique du robot, pas une inquiétude théorique.

## La solution : un seul propriétaire par ressource physique

| Ressource | Avant | Après |
|---|---|---|
| Bras (`G1ArmActionClient`) | 2 instances possibles (app tablette + agent) | **1 seule**, dans `g1_driver` (ROS2). Les deux apps en deviennent clientes. |
| Mains (Modbus `.210`/`.211`) | 2 connexions possibles (app tablette + `hand_idle.py` de l'agent, +`shake_hand.py` séparément) | **1 seule**, dans `g1_hands` (ROS2), animation idle comprise |
| Caméra UGREEN | 3 lectures indépendantes du même fichier (déjà traité à l'étape précédente) | 1 topic ROS2 |
| Audio (TTS) | Utilisé uniquement par l'agent, aucun conflit constaté | **Inchangé** — pas de fausse unification là où il n'y a pas de risque |

## Ce qui a été ajouté à `g1_driver`/`g1_hands` (extension du travail précédent)

- **`g1_msgs/srv/SetHandIdle.srv`** — active/désactive l'animation de fond
- **`g1_hands/hands_node.py`** — l'animation idle (respiration, bruit
  organique, synergie inter-doigts) est portée telle quelle depuis
  `robot/hand_idle.py` de l'agent, avec un verrou d'E/S unique partagé
  entre lecture d'état, geste discret et idle — c'est ce verrou qui
  élimine la course
- **`g1_msgs/srv/ArmExecuteActionRaw.srv`** + service correspondant dans
  `g1_driver` — passerelle brute pour `robot/shake_hand.py`, dont la
  séquence (lever le bras, attendre un contact capteur, baisser le bras)
  ne rentre pas dans le moule "geste nommé avec reset automatique"
- **Coordination croisée** : `g1_driver` appelle maintenant
  `/g1/hand_idle/enable(False)` avant `ExecuteAction` et `(True)` après —
  reproduit exactement l'ancien `hand_idle.stop()`/`start()` autour des
  gestes bras, mais géré côté serveur au lieu de chaque appelant

## Ce qui change côté agent CDG (`g1-agent-CDG/`)

Fichiers remplacés (dans `patched_repo_files/`, mêmes chemins que ton
dépôt) :

- **`robot/ros_bridge.py`** (nouveau) — le nœud ROS2 persistant + les
  appels bloquants (`execute_arm_gesture`, `release_arm_gesture`,
  `set_hand_idle`, `execute_action_raw`)
- **`robot/hardware.py`** — garde l'`AudioClient` local (pas de risque,
  pas touché), appelle `ros_bridge.init()` à la place de créer son propre
  `G1ArmActionClient`. `get_arm_client()` lève maintenant une erreur
  explicite plutôt que de retourner `None` silencieusement, pour détecter
  vite tout code non migré.
- **`robot/gestures.py`** — même signature (`execute_gesture`,
  `relacher_bras`, `ACTION_MAP`), délègue à `ros_bridge`
- **`robot/hand_idle.py`** — même signature (`start`, `stop`), délègue à
  `ros_bridge`
- **`robot/shake_hand.py`** — 3 appels `arm_client.ExecuteAction(...)`
  remplacés par `ros_bridge.execute_action_raw(...)`

**`main.py` n'a besoin d'aucune modification** — `hardware.init()` garde
exactement la même signature, tous les appelants de
`execute_gesture`/`relacher_bras`/`hand_idle.start()`/`hand_idle.stop()`
(dans `tools/gesture_tool.py`, `agent/events.py`,
`vision/rps/rps_game_runner.py`) continuent de fonctionner sans changement.

## Ce qui reste un point ouvert, volontairement pas traité ici

`robot/shake_hand.py` ouvre encore sa **propre connexion Modbus** directe
(`HandControl`) pour le grip pendant la poignée de main, en parallèle du
verrou côté `g1_hands`. Ce n'est pas une régression (ce risque existait
déjà avant), mais ce n'est pas non plus résolu : une vraie solution
demanderait une action ROS2 à feedback continu (force de préhension en
temps réel) plutôt qu'un service ponctuel — plus gros chantier, à faire
en session dédiée si tu veux aller jusqu'au bout. Je préfère te le dire
clairement plutôt que de laisser croire que tout est unifié à 100%.

## Fichiers modifiés dans `g1-agent-CDG/` (dans `patched_repo_files/`, mêmes chemins que ton dépôt)

**Couche bras/mains** (nouveau dans cette étape) :
- `robot/ros_bridge.py`, `robot/hardware.py`, `robot/gestures.py`,
  `robot/hand_idle.py`, `robot/shake_hand.py` — voir tableau ci-dessus

**Couche vision** (reprise de l'étape précédente, incluse ici pour avoir
un seul livrable complet) :
- `vision/fall_detection/detection/camera.py`,
  `vision/fall_detection/config/g1.yaml`
- `vision/fire_detection/detection/camera.py`,
  `vision/fire_detection/config/g1.yaml`

## Construire et lancer

```bash
cd g1_ws
colcon build --symlink-install
source install/setup.bash

# tout d'un coup : driver, mains, telemetrie, camera, vision, pont app tablette
ros2 launch g1_bringup g1_bringup.launch.py
```

Puis, sur le Jetson, lance l'agent CDG comme avant (`python3.8 main.py`)
et l'app Flutter comme avant — les deux se connectent maintenant au même
`g1_driver`/`g1_hands` au lieu de posséder chacun leur bout du SDK.

## Débogage

```bash
ros2 service call /g1/hand_idle/enable g1_msgs/srv/SetHandIdle "{enable: true}"
ros2 topic echo /g1/hand_state/right
ros2 node list      # tu dois voir g1_driver_node, g1_hands_node, g1_bridge_node,
                     # ET g1_agent_cdg_ros_bridge (l'agent vocal) en meme temps
```
