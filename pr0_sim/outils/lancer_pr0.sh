#!/bin/bash
# Lance la simulation du rover PR0 (rover seul) : Gazebo + nœuds de mission + centre de commande.
# Usage : lancer_pr0.sh [T3|T1] [autres arguments ros2 launch, ex. mission:=false]
# À la sortie, quelle qu'elle soit (fenêtre Gazebo fermée, Ctrl+C, fenêtre Windows fermée), tout est arrêté :
# le serveur Gazebo est un petit-enfant de « ros2 launch » (lancé via ruby) et lui survivait sinon, orphelin, à 100 % de CPU.
ulimit -c 0   # pas de copie mémoire (core dump) : elles remplissaient le disque Windows
CRAN=${1:-T3}; shift 2>/dev/null

nettoyer() {
  # Les motifs [x]yz évitent que pkill ne vise ce script lui-même.
  pkill -INT -f "[r]os2 launch pr0_sim" 2>/dev/null
  for _ in 1 2 3 4 5 6; do pgrep -f "[r]os2 launch pr0_sim" >/dev/null || break; sleep 0.5; done
  pkill -9 -f "[r]os2 launch pr0_sim" 2>/dev/null
  pkill -9 -f "[g]z sim" 2>/dev/null
  pkill -9 -f "[p]arameter_bridge" 2>/dev/null
  pkill -9 -f "[l]ib/pr0_sim/" 2>/dev/null
  pkill -9 -f "[r]obot_state_publisher" 2>/dev/null
}

# restes d'une session précédente : ils publieraient sur les mêmes sujets
nettoyer
sleep 1

source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
echo "Simulation PR0 (cran $CRAN) : centre de commande sur http://127.0.0.1:8765"
echo "Bilan en fin de mission dans ~/pr0_rapports/ (\\\\wsl.localhost\\Ubuntu$HOME/pr0_rapports)."

ros2 launch pr0_sim pr0.launch.py cran:=$CRAN "$@" &
LANCEMENT=$!

# Gardien détaché : si ce script est tué brutalement (fenêtre Windows fermée), il nettoie quand même.
MOI=$$
setsid bash -c "
  while kill -0 $MOI 2>/dev/null && kill -0 $LANCEMENT 2>/dev/null; do sleep 1; done
  sleep 2
  $(declare -f nettoyer)
  nettoyer
" >/dev/null 2>&1 < /dev/null &

trap 'nettoyer; exit 0' HUP INT TERM
wait $LANCEMENT
nettoyer
echo "Simulation arrêtée proprement."
