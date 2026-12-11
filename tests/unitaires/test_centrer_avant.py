"""Tests de l'outil Centrer (missions/centrer.py) avec la caméra avant, sans ROS.

La caméra avant n'est pas encore sur le drone, et aucun nœud ne lit celle de la simu : ces tests vérifient le calcul de l'outil (se placer
face à une cible, à une distance donnée, cap vers elle), qui restera le même avec la vraie caméra.

Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
sys.path.insert(0, str(Path(__file__).resolve().parent))
from droneload_vol.missions.centrer import Centrer, ecart_vertical  # noqa: E402
from droneload_vol.missions.trajet import Trajet, ecart_angle  # noqa: E402
from droneload_vol.reperes import Camera, quaternion_cap  # noqa: E402
from test_centrer import Drone, Log, crochet, voler  # noqa: E402

CAMERA_AVANT = Camera((0.10, 0.0, 0.05), (0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0))


def test_face_a_la_cible_sur_sa_normale():
    c, d = Centrer(Log(), 'avant', distance=1.5), Drone(x=3.0, y=0.5)
    c.voir((0.0, 0.0, 1.2), 0, normale=(1.0, 0.0, 0.0))
    x, y = c.commande(d, 0)
    assert math.hypot(x - 1.5, y) < 1e-9
    assert abs(ecart_angle(c.cap, math.pi)) < 1e-9      # regarde vers -x, la cible


def test_cote_du_drone():
    """Normale vers +x (recto), drone côté -x (verso) : il se place côté -x."""
    c, d = Centrer(Log(), 'avant', distance=1.0), Drone(x=-2.0, y=0.3)
    c.voir((0.0, 0.0, 1.0), 0, normale=(1.0, 0.0, 0.0))
    x, y = c.commande(d, 0)
    assert math.hypot(x + 1.0, y) < 1e-9
    assert abs(ecart_angle(c.cap, 0.0)) < 1e-9


def test_sans_normale_sur_la_droite_cible_drone():
    c, d = Centrer(Log(), 'avant', distance=1.0), Drone(x=0.0, y=3.0)
    c.voir((0.0, 0.0, 1.0), 0)
    x, y = c.commande(d, 0)
    assert math.hypot(x, y - 1.0) < 1e-9
    assert abs(ecart_angle(c.cap, -math.pi / 2)) < 1e-9


def test_normale_presque_verticale_ignoree():
    c, d = Centrer(Log(), 'avant', distance=1.0), Drone(x=0.0, y=2.0)
    c.voir((0.0, 0.0, 1.0), 0, normale=(0.1, 0.0, 1.0))  # face presque à plat : pas de normale
    assert c.normale is None
    x, y = c.commande(d, 0)
    assert math.hypot(x, y - 1.0) < 1e-9


def test_decalage_de_la_camera():
    """point_drone = position de la caméra : c'est elle qui est à distance de la cible."""
    camera = (0.10, 0.05)
    c, d = Centrer(Log(), 'avant', point_drone=camera, distance=1.0), Drone(x=3.0, y=0.0)
    c.voir((0.0, 0.0, 1.0), 0, normale=(1.0, 0.0, 0.0))
    d.x, d.y = c.commande(d, 0)
    d.cap = c.cap
    cx, cy = crochet(d, camera)
    assert math.hypot(cx - 1.0, cy) < 1e-9


def test_normale_basculee_lissee_dans_le_bon_sens():
    c = Centrer(Log(), 'avant')
    c.voir((0.0, 0.0, 1.0), 0, normale=(1.0, 0.0, 0.0))
    c.voir((0.0, 0.0, 1.0), 0.1, normale=(-1.0, 0.1, 0.0))   # même face, vue dans l'autre sens
    assert c.normale[0] > 0.99


def test_convergence_position_et_cap():
    c, t, d = Centrer(Log(), 'avant', distance=1.0), Trajet(Log(), precision=0.03), Drone(x=2.5, y=-1.0, cap=2.0)
    voler(c, t, d, 20, cible=(0.0, 0.0, 1.0))
    c.voir((0.0, 0.0, 1.0), 20, normale=(1.0, 0.0, 0.0))
    voler(c, t, d, 20, now=20, cible=(0.0, 0.0, 1.0))
    assert c.state == 'CENTRE'
    assert math.hypot(d.x - 1.0, d.y) < 0.1
    assert abs(ecart_angle(d.cap, math.pi)) < math.radians(5)


def test_pas_centre_tant_que_le_cap_est_loin():
    c, d = Centrer(Log(), 'avant', distance=1.0, duree_centre=0.0), Drone(x=1.0, y=0.0, cap=0.0)
    c.voir((0.0, 0.0, 1.0), 0, normale=(1.0, 0.0, 0.0))
    c.commande(d, 0)
    assert c.state == 'APPROCHE'                      # bonne position, mais dos à la cible
    assert c.yaw_rate(d) != 0.0
    d.cap = math.pi
    c.commande(d, 0.1)
    assert c.state == 'CENTRE'


def test_ecart_vertical():
    """Drone à 1 m, caméra 5 cm plus haut que le centre : cible à 1,5 m -> monter de 0,45 m."""
    pose = ((0.0, 0.0, 1.0), quaternion_cap(0.7))
    assert abs(ecart_vertical(pose, CAMERA_AVANT, (2.0, 0.0, 1.5)) - 0.45) < 1e-9


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
