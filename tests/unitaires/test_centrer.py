"""Tests de l'outil Centrer (missions/centrer.py) avec la caméra sol, sans ROS.

Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
from droneload_vol.missions.centrer import DEPLACEMENT_MIN, REJETS_REPRISE, Centrer  # noqa: E402
from droneload_vol.missions.trajet import Trajet  # noqa: E402

PAS = 0.05   # s, comme main_node (20 Hz)


class Log:
    def __getattr__(self, nom):
        return lambda *a, **k: None


class Drone:
    """Drone parfait : suit les vitesses (repère de la carte) et la vitesse de rotation envoyées."""

    def __init__(self, x=0.0, y=0.0, cap=0.0):
        self.x, self.y, self.cap = x, y, cap

    def get_position(self):
        return self.x, self.y

    def get_cap(self):
        return self.cap

    def appliquer(self, vx, vy, yaw_rate):
        self.x += vx * PAS
        self.y += vy * PAS
        if yaw_rate is not None:
            self.cap += yaw_rate * PAS


def voler(centrer, trajet, drone, duree, now=0.0, cible=None, point_crochet=(0.0, 0.0)):
    """Comme une mission : mesure (si cible : position de la cible), point, Trajet, cap. Renvoie l'heure de fin.
    point_crochet : position du crochet dans le repère du drone, pour simuler ce que voit la caméra (inutile ici :
    la mesure est déjà dans le repère de la carte)."""
    for i in range(round(duree / PAS)):
        t = now + i * PAS
        if cible is not None:
            centrer.voir(cible, t)
        point = centrer.commande(drone, t)
        if point is not None and centrer.doit_viser(trajet):
            trajet.aller_a(*point)
        vx, vy, w = trajet.commande(drone, t)
        yaw = centrer.yaw_rate(drone)
        drone.appliquer(vx, vy, yaw if yaw is not None else w)
    return now + round(duree / PAS) * PAS


def crochet(drone, point_drone):
    fx, fy = point_drone
    c = drone.cap
    return drone.x + fx * math.cos(c) - fy * math.sin(c), drone.y + fx * math.sin(c) + fy * math.cos(c)


def test_sans_cible():
    c, d = Centrer(Log()), Drone()
    assert c.commande(d, 0) is None and c.state == 'SANS_CIBLE'


def test_convergence_et_centre():
    c, t, d = Centrer(Log()), Trajet(Log(), precision=0.03), Drone()
    voler(c, t, d, 15, cible=(2.0, 1.0, 0.0))
    assert c.state == 'CENTRE'
    assert math.hypot(d.x - 2.0, d.y - 1.0) < 0.1
    assert c.yaw_rate(d) is None                       # caméra sol : cap libre


def test_centre_seulement_apres_duree():
    c, d = Centrer(Log(), duree_centre=1.0), Drone(x=1.0, y=1.0)
    for i in range(19):                                # 0,9 s sur la cible
        c.voir((1.0, 1.0), i * PAS)
        c.commande(d, i * PAS)
    assert c.state == 'APPROCHE'
    c.voir((1.0, 1.0), 1.0)
    c.commande(d, 1.0)
    assert c.state == 'CENTRE'


def test_crochet_decale_selon_le_cap():
    crochet_drone = (0.2, 0.1)                         # 20 cm devant, 10 cm à gauche du centre
    for cap in (0.0, math.pi / 2, -2.0):
        c, d = Centrer(Log(), point_drone=crochet_drone), Drone(cap=cap)
        point = c.commande(d, 0) if c.voir((1.0, -1.0), 0) else None
        d.x, d.y = point                               # drone posé sur le point calculé
        cx, cy = crochet(d, crochet_drone)
        assert math.hypot(cx - 1.0, cy + 1.0) < 1e-9
    c, t, d = Centrer(Log(), point_drone=crochet_drone), Trajet(Log(), precision=0.03), Drone(cap=0.7)
    voler(c, t, d, 15, cible=(-1.5, 0.5))
    cx, cy = crochet(d, crochet_drone)
    assert c.state == 'CENTRE' and math.hypot(cx + 1.5, cy - 0.5) < 0.1


def test_sort_de_centre_au_dela_de_la_reprise():
    c, d = Centrer(Log(), tolerance=0.1, duree_centre=0.0), Drone()
    c.voir((0.0, 0.0), 0)
    c.commande(d, 0)
    assert c.state == 'CENTRE'
    d.x = 0.15                                         # entre tolérance et 2 x tolérance : reste centré
    c.voir((0.0, 0.0), 0.1)
    c.commande(d, 0.1)
    assert c.state == 'CENTRE'
    d.x = 0.25
    c.voir((0.0, 0.0), 0.2)
    c.commande(d, 0.2)
    assert c.state == 'APPROCHE'


def test_perdu_puis_retrouve():
    c, d = Centrer(Log(), delai_perte=2.0, duree_centre=0.0), Drone()
    c.voir((0.0, 0.0), 0)
    c.commande(d, 0)
    assert c.state == 'CENTRE'
    assert c.commande(d, 2.5) == (0.0, 0.0) and c.state == 'PERDU'   # dernier point gardé
    c.voir((0.0, 0.0), 3.0)
    c.commande(d, 3.0)
    assert c.state == 'CENTRE'


def test_mesure_aberrante_rejetee_puis_reprise():
    c = Centrer(Log())
    c.voir((0.0, 0.0), 0)
    assert not c.voir((2.0, 0.0), 0.1)                 # saut de 2 m : rejeté
    assert c.position[:2] == (0.0, 0.0)
    for i in range(REJETS_REPRISE - 2):
        assert not c.voir((2.0, 0.0), 0.2 + i * 0.1)
    assert c.voir((2.0, 0.0), 1.0)                     # 5 mesures d'accord : nouvelle cible
    assert c.position[:2] == (2.0, 0.0)


def test_lissage():
    c = Centrer(Log())
    c.voir((0.0, 0.0), 0)
    c.voir((0.1, 0.0), 0.1)
    assert 0.0 < c.position[0] < 0.1


def test_cible_de_la_carte_puis_mesure():
    c, t, d = Centrer(Log()), Trajet(Log(), precision=0.03), Drone()
    c.cible((1.0, 0.0))
    voler(c, t, d, 10)
    assert c.state == 'APPROCHE'                       # jamais vue : pas centrée
    assert abs(d.x - 1.0) < 0.1
    c.voir((1.3, 0.0), 10)                             # la mesure remplace le point de la carte
    assert c.position[:2] == (1.3, 0.0)
    voler(c, t, d, 10, now=10, cible=(1.3, 0.0))
    assert c.state == 'CENTRE'


def test_doit_viser_seulement_si_le_point_bouge():
    c, t, d = Centrer(Log()), Trajet(Log()), Drone()
    c.voir((1.0, 0.0), 0)
    c.commande(d, 0)
    assert c.doit_viser(t)
    t.aller_a(*c.point)
    c.position = (1.0 + DEPLACEMENT_MIN / 2, 0.0, 0.0)
    c.commande(d, 0.1)
    assert not c.doit_viser(t)
    c.position = (1.0 + 2 * DEPLACEMENT_MIN, 0.0, 0.0)
    c.commande(d, 0.2)
    assert c.doit_viser(t)


def test_position_inconnue():
    class SansPosition(Drone):
        def get_position(self):
            return None
    c = Centrer(Log())
    c.voir((1.0, 0.0), 0)
    assert c.commande(SansPosition(), 0) is None


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
