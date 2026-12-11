"""Test de l'outil Centrer avec la caméra sol (mode centrer_aruco), par MQTT seulement.

Décollage depuis l'ArUco 0, montée à 1,5 m et déplacement de ~0,3 m de côté (mode deplacement : l'ArUco reste
dans le champ de la caméra), puis mode centrer_aruco sur l'ArUco 0 (set_class « 0 ») et vérifie :
- centrer_aruco:CENTRE atteint ;
- vérité Gazebo : centre du drone (crochet_position = 0, 0 par défaut) à moins de TOLERANCE du centre de l'ArUco 0
  (le centrage se fait sur ce que voit la caméra : la dérive de l'EKF n'y entre pas) ;
- ArUco absent (set_class « 42 ») : SANS_CIBLE, le drone reste en stationnaire (moins de 0,1 m/s) ;
puis atterrissage.

La caméra avant n'est pas sur le drone, et aucun nœud ne lit encore celle de la simu : ce mode-là n'est testé qu'en unitaire
(tests/unitaires/test_centrer_avant.py).

Repère : sans UWB, l'origine de l'EKF est le départ du drone ; avec --uwb (PARAM_UWB=uwb), c'est celui de Gazebo.

Lancement : python3 tests/run.py centrer centrer_uwb, qui prépare la simu (avec le service drone).
À la main : docker compose --profile drone up -d, drone au départ (sim/scripts/reset_drone.sh), puis
docker compose exec companion bash -lc 'python3 tests/simu/centrer.py [--uwb]'. Code de sortie 0 si tout est OK, 1 sinon.
"""
import argparse
import math
import sys
import time

from commun import ClientMqtt, Etapes, Radio, position_sdf, verifier_uwb

ARUCO_0 = position_sdf('aruco_0')[:2]
DECALAGE = (0.25, 0.2)    # m depuis l'ArUco 0 (point de départ)
HAUTEUR = 1.5             # m : champ de ±0,5 m au sol, l'ArUco reste vu après le décalage
TOLERANCE = 0.10          # m, centre du drone / centre de l'ArUco (vérité)
DERIVE_MAX = 0.3          # m en 3 s sans cible : 0,1 m/s, « arrêté » comme dans tests/simu/trajet.py (stationnaire au
                          # flux optique : ~0,1 m de dérive en 3 s vu en simu)


def verite(drone):
    v = (drone.position or {}).get('verite')
    return None if not v else (v['x'], v['y'])


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--uwb', action='store_true', help='simu lancée avec PARAM_UWB=uwb')
    uwb = parser.parse_args().uwb
    # Point décalé dans le repère de l'EKF : origine au départ (sur l'ArUco 0) sans UWB, celle de Gazebo avec
    point = (ARUCO_0[0] + DECALAGE[0], ARUCO_0[1] + DECALAGE[1]) if uwb else DECALAGE
    drone = ClientMqtt('centrer_test')
    radio = Radio()
    etape = Etapes('TEST DE L\'OUTIL CENTRER (caméra sol)')
    try:
        if not etape('télémétrie MQTT du drone reçue', drone.attendre(lambda: drone.telemetry is not None, 30)):
            return 1
        if not etape('MAVROS connecté', drone.attendre(lambda: drone.telemetry.get('fcu_connected'), 60)):
            return 1
        if not etape('vérité Gazebo reçue', drone.attendre(lambda: verite(drone) is not None, 30)):
            return 1
        if not verifier_uwb(etape, uwb):
            return 1

        drone.set_mode('takeoff')
        radio.guided()
        if not etape('décollage', drone.attendre(drone.en_vol, 150)):
            return 1
        drone.set_mode('deplacement')
        time.sleep(0.5)
        drone.set_point(*point, HAUTEUR)
        if not etape(f'décalé de {math.hypot(*DECALAGE):.2f} m à {HAUTEUR} m',
                     drone.attendre(lambda: drone.mission == 'deplacement:ARRIVE', 30)):
            return 1
        time.sleep(2.0)
        ecart = math.dist(verite(drone), ARUCO_0)
        etape(f'avant le centrage : {ecart:.2f} m de l\'ArUco 0 (> {2 * TOLERANCE:.2f} m)', ecart > 2 * TOLERANCE)

        drone.commande('set_class', class_name='0')
        drone.set_mode('centrer_aruco')
        debut = time.monotonic()
        if etape('centrer_aruco:CENTRE', drone.attendre(lambda: drone.mission == 'centrer_aruco:CENTRE', 30)):
            print(f'    centré en {time.monotonic() - debut:.1f} s', flush=True)
            # Position moyenne sur 2 s (drone/position à 5 Hz) : le stationnaire oscille de quelques cm
            debut_mesure = time.monotonic()
            time.sleep(2.0)
            vus = [(d['verite']['x'], d['verite']['y'], d['ekf']['x'], d['ekf']['y'])
                   for h, d in drone.historique_position if h >= debut_mesure and d.get('verite') and d.get('ekf')]
            if etape('positions reçues pendant 2 s', len(vus) >= 5):
                moyenne = [sum(v[i] for v in vus) / len(vus) for i in range(4)]
                ecart = math.dist(moyenne[:2], ARUCO_0)
                maxi = max(math.dist(v[:2], ARUCO_0) for v in vus)
                print(f'    écart EKF / vérité pendant ce temps : {math.dist(moyenne[:2], moyenne[2:]):.3f} m'
                      ' (sans UWB : origine de l\'EKF au départ)', flush=True)
                etape(f'vérité : drone à {ecart:.3f} m en moyenne du centre de l\'ArUco 0 (< {TOLERANCE} m), '
                      f'{maxi:.3f} m au plus', ecart < TOLERANCE)
            etape('toujours centré 2 s après', drone.mission == 'centrer_aruco:CENTRE')

        # ArUco absent du terrain : aucune cible, le drone reste sur place
        avant = verite(drone)
        drone.commande('set_class', class_name='42')
        drone.set_mode('centrer_aruco')
        time.sleep(3.0)
        etape('ArUco 42 absent : centrer_aruco:SANS_CIBLE', drone.mission == 'centrer_aruco:SANS_CIBLE')
        bouge = math.dist(verite(drone), avant)
        etape(f'drone resté sur place : {bouge:.2f} m en 3 s (< {DERIVE_MAX} m)', bouge < DERIVE_MAX)

        drone.set_mode('land')
        etape('atterrissage et désarmement', drone.attendre(lambda: not drone.armed, 60))
        drone.set_mode('attente')
    finally:
        drone.atterrir_si_arme()
        radio.fermer()
        drone.fermer()
    return etape.fin()


if __name__ == '__main__':
    sys.exit(main())
