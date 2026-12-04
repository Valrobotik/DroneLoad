#!/bin/bash
# Lance et gère la simulation sans retenir les -f de docker compose (voir docs/simulation.md).
# Utilisable depuis n'importe quel dossier : ./sim/run.sh (racine) ou ./run.sh (depuis sim/).
#
#   ./run.sh [options]         démarre la simu (Linux : compose.linux.yml ajouté automatiquement)
#   ./run.sh stop              arrête tout (docker compose down)
#   ./run.sh status            état des conteneurs
#   ./run.sh logs [service]    suit les logs (tous les services par défaut)
#   ./run.sh shell             shell ROS 2 dans companion (exit pour en sortir)
#   ./run.sh test              test de fumée (décollage, stationnaire, atterrissage)
#
# Options de démarrage : --gpu (GPU NVIDIA), --pi (limites CPU/RAM de la Pi), --gui (GUI Gazebo web),
# --foxglove (Foxglove bridge), --drone (code du drone, profil drone), --outils (GUI Gazebo + RViz +
# rqt_graph dans le navigateur, barre des tâches en bas pour passer d'une fenêtre à l'autre),
# --build (reconstruit les images avant de lancer).
set -e
cd "$(dirname "$0")"   # dossier du compose.yml

GUI_URL=http://localhost:6901

fichiers="-f compose.yml"
[ "$(uname -s)" = Linux ] && fichiers="$fichiers -f compose.linux.yml"
profils=""
build=""
outils=""

commande=up
case "$1" in
    stop|status|logs|shell|test) commande=$1; shift ;;
esac

if [ "$commande" = up ]; then
    for option in "$@"; do
        case "$option" in
            --gpu)      fichiers="$fichiers -f compose.gpu.yml" ;;
            --pi)       fichiers="$fichiers -f compose.pi.yml" ;;
            --gui)      profils="$profils --profile gui" ;;
            --foxglove) profils="$profils --profile foxglove" ;;
            --drone)    profils="$profils --profile drone" ;;
            --outils)   profils="$profils --profile gui"; outils=1 ;;
            --build)    build="--build" ;;
            *) echo "Option inconnue : $option (voir l'en-tête de $0)" >&2; exit 1 ;;
        esac
    done
fi

# Tous les profils pour stop/status/logs : sinon les services à profil (gz-gui, drone...) sont oubliés
tous_profils="--profile gui --profile foxglove --profile drone"
compose() { docker compose $fichiers "$@"; }

# Attend que la GUI web (KasmVNC de gz-gui) réponde, 60 s au plus
attendre_gui() {
    echo "Attente de la GUI sur $GUI_URL..."
    for _ in $(seq 60); do
        (exec 3<>/dev/tcp/127.0.0.1/6901) 2>/dev/null && return 0
        # gz-gui arrêté (Xvnc ou Gazebo planté) : inutile d'attendre
        if [ "$(docker inspect -f '{{.State.Running}}' "$(compose ps -aq gz-gui)" 2>/dev/null)" != true ]; then
            echo "gz-gui s'est arrêté, dernières lignes de ses logs :" >&2
            compose logs --tail 15 gz-gui | grep -v -E '^\S+\s+\| +(#|Object)' >&2
            return 1
        fi
        sleep 1
    done
    echo "La GUI ne répond pas sur $GUI_URL (./run.sh logs gz-gui)" >&2
    return 1
}

# RViz, rqt_graph et la barre des tâches tint2 sur l'écran de la GUI web (DISPLAY :1 de gz-gui)
lancer_outils() {
    # gui.sh écrit sa config openbox puis lance openbox : on attend openbox pour ne pas être écrasé
    compose exec -T gz-gui bash -c 'for _ in $(seq 30); do pgrep -x openbox >/dev/null && break; sleep 1; done
mkdir -p ~/.config/openbox
cat > ~/.config/openbox/rc.xml <<XML
<openbox_config xmlns="http://openbox.org/3.4/rc">
  <margins><bottom>32</bottom></margins>
  <applications><application class="*" type="normal"><maximized>yes</maximized><decor>no</decor></application></applications>
</openbox_config>
XML
DISPLAY=:1 openbox --reconfigure'
    # Déjà ouvert (run.sh --outils relancé) : pas de seconde fenêtre
    for programme in "tint2" "rviz2" "rqt_graph"; do
        compose exec -d -e DISPLAY=:1 gz-gui bash -lc "pgrep -f '(^|/)$programme( |\$)' >/dev/null || exec $programme"
    done
}

case "$commande" in
    up)
        # Fenêtres des conteneurs (station sol, RViz lancé à la main) sur l'écran du PC : autorise root local
        # Non bloquant : sans écran (SSH, DISPLAY faux), la simu démarre quand même
        if [ -n "$DISPLAY" ] && command -v xhost >/dev/null; then
            xhost +SI:localuser:root >/dev/null 2>&1 \
                || echo "Écran $DISPLAY injoignable : fenêtres des conteneurs impossibles (export DISPLAY=:0 ?)" >&2
        fi
        compose $profils up -d $build
        compose $tous_profils ps --format 'table {{.Service}}\t{{.Status}}'
        if [ -n "$profils" ] && [[ "$profils" == *gui* ]]; then
            attendre_gui
            [ -n "$outils" ] && lancer_outils
            echo
            echo "GUI : $GUI_URL$([ -n "$outils" ] && echo ' (Gazebo, RViz, rqt_graph : barre des tâches en bas)')"
            command -v xdg-open >/dev/null && xdg-open "$GUI_URL" >/dev/null 2>&1 &
        fi
        echo
        echo "QGroundControl : TCP localhost:5760    Dashboard : python ground/launch.py --broker localhost"
        echo "Shell ROS 2 : ./run.sh shell    Arrêt : ./run.sh stop"
        ;;
    stop)   compose $tous_profils down ;;
    status) compose $tous_profils ps --format 'table {{.Service}}\t{{.Status}}' ;;
    logs)   compose $tous_profils logs -f --tail 50 "$@" ;;
    shell)  compose exec companion bash -l ;;
    test)   compose exec companion bash -lc 'python3 sim/scripts/smoke_test.py' ;;
esac
