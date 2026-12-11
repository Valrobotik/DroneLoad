#!/bin/bash
# Compile le sketch de l'ESP32 (robot/esp32/esp32.ino, tel quel) pour Linux avec la couche de simulation de
# ce dossier, puis le lance. Utilisé par le service esp32 de sim/compose.yml ; à la main, depuis sim/ :
#   docker compose exec companion bash sim/esp32/lancer.sh
# Binaire dans /tmp (rien d'écrit dans le repo).
set -e
ICI="$(cd "$(dirname "$0")" && pwd)"
SKETCH="$ICI/../../robot/esp32"
BINAIRE=/tmp/esp32_simu
g++ -std=c++17 -O1 -Wall -Wextra -DSIMU -I"$ICI" -I"$SKETCH" \
    -x c++ "$SKETCH/esp32.ino" -x none "$ICI/simu.cpp" -o "$BINAIRE"
echo "Sketch de l'ESP32 compilé pour la simu"
exec "$BINAIRE"
