"""Tests de l'outil Hauteur (missions/hauteur.py) et de la hauteur dans Deplacement, sans ROS.

Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
from droneload_vol.missions.deplacement import Deplacement  # noqa: E402
from droneload_vol.missions.hauteur import VITESSE_MAX, Hauteur  # noqa: E402

PAS = 0.05   # s, comme main_node (20 Hz)


class Log:
    def __getattr__(self, nom):
        return lambda *a, **k: None


class Drone:
    """Drone parfait : suit les vitesses envoyées."""

    def __init__(self, z=1.0):
        self.x, self.y, self.z = 0.0, 0.0, z
        self.fiable = True
        self.stationnaires = 0

    def get_hauteur(self):
        return self.z if self.fiable else None

    def get_position(self):
        return self.x, self.y

    def hover(self):
        self.stationnaires += 1

    def send_velocity_local(self, vx, vy, vz):
        self.x, self.y, self.z = self.x + vx * PAS, self.y + vy * PAS, self.z + vz * PAS


def voler(hauteur, drone, duree, now=0.0):
    """Applique vz pendant duree ; vitesses envoyées."""
    vitesses = []
    for i in range(round(duree / PAS)):
        v = hauteur.vz(drone, now + i * PAS)
        vitesses.append(v)
        drone.z += v * PAS
    return vitesses


def test_montee_et_descente_plafonnees():
    for cible in (1.5, 0.7):
        h, d = Hauteur(Log()), Drone()
        h.set_cible(cible)
        vitesses = voler(h, d, 10)
        assert h.state == 'ATTEINTE' and abs(d.z - cible) < 0.06
        assert max(map(abs, vitesses)) <= VITESSE_MAX + 1e-9
        assert all(v * (cible - 1.0) >= 0 for v in vitesses)


def test_sans_cible():
    h, d = Hauteur(Log()), Drone()
    assert h.vz(d, 0) == 0.0 and h.state == 'SANS_CIBLE'


def test_bornes():
    h = Hauteur(Log(), 0.5, 2.0)
    h.set_cible(5.0)
    assert h.cible == 2.0
    h.set_cible(0.1)
    assert h.cible == 0.5
    h.set_cible(1.9)
    assert h.corriger(0.5, 1.9, 0) and h.cible == 2.0


def test_atteinte_hysteresis():
    h, d = Hauteur(Log()), Drone(1.0)
    h.set_cible(1.0)
    h.vz(d, 0)
    d.z = 1.08
    assert h.vz(d, 0.1) < 0 and h.state == 'ATTEINTE'
    d.z = 1.12
    h.vz(d, 0.2)
    assert h.state == 'EN_COURS'


def test_hauteur_perdue_courte_puis_longue():
    h, d = Hauteur(Log()), Drone()
    h.set_cible(1.5)
    d.fiable = False
    assert set(voler(h, d, 1.5)) == {0.0} and h.state == 'HAUTEUR_INCONNUE'
    d.fiable = True
    assert h.vz(d, 2.0) > 0 and h.state == 'EN_COURS'
    d.fiable = False
    voler(h, d, 2.5, 3.0)
    assert h.state == 'ECHEC'
    d.fiable = True
    assert h.vz(d, 6.0) == 0.0 and h.state == 'ECHEC'
    h.reset()
    assert h.vz(d, 6.1) > 0


def test_correction_lissee():
    h = Hauteur(Log())
    assert h.corriger(0.2, 1.0, 0.0) and abs(h.cible - 1.2) < 1e-9   # première : telle quelle
    assert h.corriger(0.4, 1.0, 0.1) and abs(h.cible - (0.7 * 1.2 + 0.3 * 1.4)) < 1e-9


def test_premiere_correction_remplace_une_cible_donnee():
    h = Hauteur(Log())
    h.set_cible(0.6)
    assert h.corriger(0.3, 1.5, 0.0) and abs(h.cible - 1.8) < 1e-9


def test_mesure_aberrante_puis_accord():
    h = Hauteur(Log())
    h.corriger(0.0, 1.0, 0.0)
    assert not h.corriger(0.8, 1.0, 0.1) and h.cible == 1.0
    assert h.corriger(0.0, 1.0, 0.2)   # une bonne mesure remet le compte à zéro
    for i in range(4):
        assert not h.corriger(0.8 + 0.01 * i, 1.0, 0.3)
    assert h.corriger(0.8, 1.0, 0.4) and abs(h.cible - 1.81) < 0.02


def test_rejets_en_desaccord():
    h = Hauteur(Log())
    h.corriger(0.0, 1.0, 0.0)
    for i in range(10):
        assert not h.corriger(0.9 if i % 2 else -0.9, 1.0, 0.1 * i)
    assert h.cible == 1.0


def test_figer_et_plus_de_mesure():
    h = Hauteur(Log())
    assert h.age_correction(1.0) is None
    h.corriger(0.2, 1.0, 1.0)
    h.figer()
    assert not h.corriger(0.4, 1.0, 2.0) and abs(h.cible - 1.2) < 1e-9
    assert h.age_correction(5.0) == 4.0
    assert not h.corriger(0.2, None, 6.0)


def aller(drone, dep, duree, now=0.0):
    for i in range(round(duree / PAS)):
        dep.run(drone, now + i * PAS)


def test_deplacement_avec_hauteur():
    dep, d = Deplacement(Log()), Drone()
    dep.set_point(0.0, 0.0, 1.5)   # déjà au point : il reste la hauteur
    dep.reset()
    aller(d, dep, 0.5)
    assert dep.state == 'EN_ROUTE'
    aller(d, dep, 6)
    assert dep.state == 'ARRIVE' and abs(d.z - 1.5) < 0.06
    dep.set_point(1.0, 1.0, 0.7)
    dep.reset()
    aller(d, dep, 15)
    assert dep.state == 'ARRIVE' and abs(d.x - 1) < 0.11 and abs(d.z - 0.7) < 0.06


def test_deplacement_sans_hauteur_garde_la_hauteur():
    dep, d = Deplacement(Log()), Drone(1.3)
    dep.set_point(0.0, 0.0, 1.8)
    dep.set_point(1.0, 0.0)   # l'ancienne hauteur visée est oubliée
    dep.reset()
    aller(d, dep, 10)
    assert dep.state == 'ARRIVE' and d.z == 1.3


def test_deplacement_hauteur_perdue():
    dep, d = Deplacement(Log()), Drone()
    dep.set_point(5.0, 0.0)
    dep.reset()
    d.fiable = False
    aller(d, dep, 3)
    assert dep.state == 'ECHEC' and d.x == 0.0 and d.stationnaires > 0


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
