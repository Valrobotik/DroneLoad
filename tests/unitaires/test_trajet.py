"""Tests de l'outil Trajet (missions/trajet.py) et de son orientation vers la route, sans ROS.

Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
from droneload_vol.missions.trajet import VITESSE_AVEUGLE, Trajet  # noqa: E402

PAS = 0.05   # s, comme main_node (20 Hz)


class Log:
    def __getattr__(self, nom):
        return lambda *a, **k: None


class Drone:
    """Drone parfait : suit les vitesses (repère de la carte) et la vitesse de rotation envoyées."""

    def __init__(self, x=0.0, y=0.0, cap=0.0):
        self.x, self.y, self.cap = x, y, cap
        self.cap_connu = True

    def get_position(self):
        return self.x, self.y

    def get_cap(self):
        return self.cap if self.cap_connu else None

    def appliquer(self, vx, vy, yaw_rate):
        self.x += vx * PAS
        self.y += vy * PAS
        if yaw_rate is not None:
            self.cap += yaw_rate * PAS


def voler(trajet, drone, duree, now=0.0):
    """Applique la commande pendant duree ; liste des (vx, vy, yaw_rate) envoyés."""
    commandes = []
    for i in range(round(duree / PAS)):
        c = trajet.commande(drone, now + i * PAS)
        drone.appliquer(*c)
        commandes.append(c)
    return commandes


def test_sans_consigne():
    t, d = Trajet(Log()), Drone()
    assert t.commande(d, 0) == (0.0, 0.0, None) and t.state == 'SANS_CONSIGNE'


def test_aller_a_freinage_arrivee():
    t, d = Trajet(Log(), vitesse_max=0.5), Drone()
    t.aller_a(2.0, 0.0)
    c = voler(t, d, 10)
    assert max(math.hypot(vx, vy) for vx, vy, _ in c) <= 0.5 + 1e-9
    assert t.state == 'ARRIVE' and abs(d.x - 2.0) < 0.1 and d.y == 0.0
    assert all(w is None for _, _, w in c)                    # cap libre sans orienter
    vitesses = [math.hypot(vx, vy) for vx, vy, _ in c if vx or vy]
    assert vitesses[-1] < 0.15                                  # freinage à l'approche


def test_hysteresis_arrivee():
    t, d = Trajet(Log(), precision=0.1), Drone()
    t.aller_a(1.0, 0.0)
    voler(t, d, 10)
    assert t.state == 'ARRIVE'
    d.x = 0.85                                                  # dérive entre précision et 2 x précision
    vx, _, _ = t.commande(d, 20)
    assert t.state == 'ARRIVE' and vx > 0                       # reste ARRIVE mais corrige
    d.x = 0.7
    t.commande(d, 21)
    assert t.state == 'EN_ROUTE'


def test_aller_a_meme_point_garde_l_etat():
    t, d = Trajet(Log()), Drone()
    t.aller_a(1.0, 0.0)
    voler(t, d, 10)
    t.aller_a(1.0, 0.0)
    assert t.state == 'ARRIVE'


def test_decaler_repere_drone():
    for cap, attendu in ((0.0, (1.5, 0.0)), (math.pi / 2, (0.0, 1.5))):
        t, d = Trajet(Log()), Drone(cap=cap)
        assert t.decaler(d, 1.5, 0.0)
        assert all(abs(a - b) < 1e-9 for a, b in zip(t.destination, attendu))
        voler(t, d, 10)
        assert t.state == 'ARRIVE' and math.hypot(d.x - attendu[0], d.y - attendu[1]) < 0.1


def test_decaler_repere_carte_et_inconnu():
    t, d = Trajet(Log()), Drone(1.0, 2.0, cap=1.0)
    assert t.decaler(d, 0.5, -0.5, repere='carte') and t.destination == (1.5, 1.5)
    d.cap_connu = False
    assert not t.decaler(d, 1.0, 0.0) and t.destination == (1.5, 1.5)   # consigne inchangée


def test_vitesse_repere_drone_et_plafond():
    t, d = Trajet(Log(), vitesse_max=0.5), Drone(cap=math.pi / 2)
    t.vitesse(0.3, 0.0)                                         # vers l'avant = +y de la carte
    vx, vy, w = t.commande(d, 0)
    assert abs(vx) < 1e-9 and abs(vy - 0.3) < 1e-9 and w is None
    t.vitesse(2.0, 0.0)
    vx, vy, _ = t.commande(d, 0.05)
    assert abs(math.hypot(vx, vy) - 0.5) < 1e-9


def test_vitesse_duree_renouvelee():
    t, d = Trajet(Log()), Drone()
    for i in range(70):                                         # renouvelée à chaque tick : chrono gardé
        t.vitesse(0.2, 0.0, duree=3.0)
        c = t.commande(d, i * PAS)
        d.appliquer(*c)
    assert t.state == 'ARRIVE' and abs(d.x - 0.6) < 0.02
    assert t.commande(d, 4.0) == (0.0, 0.0, None)


def test_vitesse_cap_inconnu():
    t, d = Trajet(Log()), Drone()
    d.cap_connu = False
    t.vitesse(0.2, 0.0)
    assert t.commande(d, 0) == (0.0, 0.0, None) and t.state == 'ECHEC'


def test_orientation_tourne_d_abord():
    t, d = Trajet(Log(), orienter=True), Drone(cap=0.0)
    t.aller_a(0.0, 2.0)                                         # à 90° à gauche
    vx, vy, w = t.commande(d, 0)
    assert w > 0 and math.hypot(vx, vy) <= VITESSE_AVEUGLE + 1e-9
    voler(t, d, 15)
    assert t.state == 'ARRIVE' and abs(d.y - 2.0) < 0.1
    assert abs(d.cap - math.pi / 2) < math.radians(10)          # face à la direction de marche


def test_orientation_cap_inconnu():
    t, d = Trajet(Log(), orienter=True), Drone()
    d.cap_connu = False
    t.aller_a(1.0, 0.0)
    assert t.commande(d, 0) == (0.0, 0.0, None) and t.state == 'ECHEC'
    t.aller_a(2.0, 0.0)                                         # nouvelle consigne : repart
    d.cap_connu = True
    t.commande(d, 1)
    assert t.state == 'EN_ROUTE'


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
