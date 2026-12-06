#!/usr/bin/env bash
exec > >(tee /tmp/kill_sim.log) 2>&1   # journal : cat /tmp/kill_sim.log
# Arrête toute la simulation MowgliNext, en douceur d'abord, en force ensuite.
# À placer dans /home/oldtour/mowglinext/.vscode/kill_sim.sh puis : chmod +x

PATTERNS=(
  "ros2 launch" "launch_ros" "--ros-args"
  "/opt/ros/" "/opt/lyrical_vendor" "/ros2_ws/" "/install/" "mowgli_"
  "webots" "webots-bin" "rviz" "rqt" "foxglove" "gzclient" "gzserver"
  "gdbserver" "cpptools-srv" "MIEngine" "/usr/bin/gdb"
  "lldb-server" "vscode-lldb"
  "ros2-daemon"
)

# "--" indispensable : sans lui pkill prend "--ros-args" pour une option invalide
hit() { for p in "${PATTERNS[@]}"; do pkill "-$1" -f -- "$p" 2>/dev/null; done; }
alive() { pgrep -f -- "--ros-args|webots" >/dev/null; }

echo "→ Phase 1 : arrêt propre via ros2 launch (SIGINT, 10 s max)"
pkill -INT -f -- "ros2 launch" 2>/dev/null
pkill -INT -f -- "launch_ros" 2>/dev/null
for _ in $(seq 1 10); do alive || break; sleep 1; done

if alive; then
  echo "→ Phase 2 : SIGTERM sur tout ce qui reste"
  hit TERM
  sleep 2
fi

if alive; then
  echo "→ Phase 3 : SIGKILL (survivants)"
  hit KILL
  sleep 1
fi

# Nettoyage de la mémoire partagée DDS
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
pkill -KILL -f -- "ros2-daemon" 2>/dev/null

echo "✔ Terminé ($(date +%T)). Survivants éventuels :"
pgrep -af -- "--ros-args|webots|lldb-server" || echo "  aucun"
