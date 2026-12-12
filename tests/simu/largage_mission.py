"""Test de la mission largage (missions/largage.py) : descente à hauteur_largage, crochet, remontée.

Même simu que largage.py (objet accroché sous le drone, posé sur l'ArUco 0, remis par reset_drone.sh), mais
le crochet est ouvert par la mission et non par set_hook. Drone déjà au-dessus de la cible au départ (la
mission commence drone centré). Étapes :
- objet à sa place sous le crochet ;
- décollage, puis montée à HAUTEUR_DEPART (mode deplacement, sur place) ;
- set_mode largage : largage:DESCENTE, puis largage:LARGAGE à hauteur_largage (paramètre de main_node),
  crochet ouvert par la mission, objet lâché ;
- premier contact de l'objet sur l'ArUco 0 (vérité Gazebo) ;
- largage:TERMINE, drone remonté à takeoff_altitude ; atterrissage.
Hauteurs mesurées sur la vérité Gazebo, par rapport au drone posé au départ (≈ hauteur de l'EKF).

Lancement : python3 tests/run.py largage_mission, qui prépare la simu. À la main : simu lancée avec le code du
drone (docker compose --profile drone up -d), drone et objet au départ (sim/scripts/reset_drone.sh), puis
docker compose exec companion bash -lc 'python3 tests/simu/largage_mission.py'
Code de sortie 0 si tout est OK, 1 sinon.
"""
import sys
import time

import rclpy

from commun import TAKEOFF_ALT, Etapes, Radio, param_drone
from largage import CIBLE, CIBLE_COTE, CIBLE_XY, LargageTest

HAUTEUR_DEPART = 1.6     # m au-dessus du départ : hauteur avant le largage
TOLERANCE = 0.15         # m, hauteurs mesurées sur la vérité Gazebo
DELAI = 40.0             # s pour chaque phase de la mission (la mission échoue elle-même à 30 s)


def main():
    rclpy.init()
    node = LargageTest()
    radio = Radio()
    step = Etapes('TEST DE LA MISSION LARGAGE')

    def hauteur():
        return node.drone.position.z - z_sol

    def attendre_etat(etat, timeout):
        return node.wait_for(lambda: node.mqtt.mission == etat
                             or (node.mqtt.mission or '').endswith((':ECHEC', ':REFUSE')), timeout) \
            and node.mqtt.mission == etat

    try:
        if not step('télémétrie MQTT, MAVROS et poses Gazebo du drone et de l\'objet reçues',
                    node.wait_for(lambda: node.mqtt.telemetry is not None and node.state.connected
                                  and node.drone is not None and node.objet is not None, 60)):
            return 1
        z_sol = node.drone.position.z
        hauteur_largage = float(param_drone('main_node', 'hauteur_largage'))
        print(f'    hauteur_largage = {hauteur_largage:.2f} m', flush=True)
        if not step(f'objet au départ à sa place sous le crochet (écart {node.ecart_crochet():.3f} m)',
                    node.sous_le_crochet()):
            return 1

        node.mqtt.set_mode('takeoff')
        node.wait_for(lambda: node.mqtt.mission == 'takeoff:ATTENTE_GUIDED', 10)
        radio.guided()
        if not step('décollage avec l\'objet', node.wait_for(lambda: node.mqtt.mission == 'takeoff:STATIONNAIRE', 150)):
            return 1

        # Montée sur place à HAUTEUR_DEPART : point visé = position actuelle de l'EKF
        node.mqtt.set_mode('deplacement')
        node.wait_for(lambda: False, 0.5)
        ekf = (node.mqtt.position or {}).get('ekf')
        if not step('position de l\'EKF reçue', ekf is not None):
            return 1
        node.mqtt.set_point(ekf['x'], ekf['y'], HAUTEUR_DEPART)
        if not step(f'montée à {HAUTEUR_DEPART} m', attendre_etat('deplacement:ARRIVE', DELAI)):
            return 1
        node.wait_for(lambda: False, 2.0)
        avant = hauteur()
        d = node.drone.position
        print(f'    drone à {avant:.2f} m en ({d.x:.2f}, {d.y:.2f}), cible {CIBLE} en '
              f'({CIBLE_XY[0]:.2f}, {CIBLE_XY[1]:.2f})', flush=True)
        if not step('objet toujours accroché', node.sous_le_crochet()):
            return 1

        node.suivre_chute = True
        node.mqtt.set_mode('largage')
        debut = time.monotonic()
        if not step('largage:LARGAGE (crochet ouvert par la mission)', attendre_etat('largage:LARGAGE', DELAI)):
            return 1
        z = hauteur()
        print(f'    crochet ouvert après {time.monotonic() - debut:.1f} s, drone à {z:.2f} m', flush=True)
        step(f'ouvert à {hauteur_largage:.2f} m (± {TOLERANCE} m) : {z:.2f} m', abs(z - hauteur_largage) < TOLERANCE)
        if not step('l\'objet touche le sol', node.wait_for(lambda: node.contact is not None, 5.0)):
            return 1
        c = node.contact.position
        dx, dy = c.x - CIBLE_XY[0], c.y - CIBLE_XY[1]
        print(f'    premier contact à ({dx:+.3f}, {dy:+.3f}) m du centre de la cible', flush=True)
        step(f'premier contact sur la cible ({CIBLE}, {CIBLE_COTE * 100:.0f} cm de côté)',
             abs(dx) < CIBLE_COTE / 2 and abs(dy) < CIBLE_COTE / 2)

        if step('largage:TERMINE', attendre_etat('largage:TERMINE', DELAI)):
            z = hauteur()
            step(f'remonté à takeoff_altitude ({TAKEOFF_ALT:.2f} m ± {TOLERANCE} m) : {z:.2f} m',
                 abs(z - TAKEOFF_ALT) < TOLERANCE)

        node.mqtt.set_mode('land')
        step('atterrissage et désarmement', node.wait_for(lambda: not node.state.armed, 60))
        node.mqtt.set_mode('attente')
    finally:
        node.mqtt.atterrir_si_arme()
        radio.fermer()
        node.mqtt.fermer()
        node.destroy_node()
        rclpy.shutdown()
    return step.fin()


if __name__ == '__main__':
    sys.exit(main())
