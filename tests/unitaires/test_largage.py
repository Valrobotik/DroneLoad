"""Tests de la mission Largage (missions/largage.py), sans ROS.

Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
from droneload_vol.missions.largage import (DELAI_HAUTEUR, DUREE_OUVERTURE, HAUTEUR_LARGAGE,  # noqa: E402
                                            HAUTEUR_REMONTEE, Largage)
from droneload_vol.outils.hauteur import DELAI_PERTE  # noqa: E402

PAS = 0.05   # s, comme main_node (20 Hz)


class Log:
    def __getattr__(self, nom):
        return lambda *a, **k: None


class Drone:
    """Drone parfait armé en GUIDED : suit les vitesses envoyées (rien hors GUIDED, comme MavrosDrone)."""

    def __init__(self, z=1.6):
        self.z = z
        self.armed, self.mode = True, 'GUIDED'
        self.fiable = True
        self.bloque = False      # ne bouge plus (hauteur jamais atteinte)
        self.envois = 0
        self.horizontal = 0.0    # plus grande vitesse horizontale demandée

    @property
    def guided(self):
        return self.armed and self.mode == 'GUIDED'

    def get_hauteur(self):
        return self.z if self.fiable else None

    def hover(self):
        pass

    def send_velocity_local(self, vx, vy, vz, yaw_rate=None):
        assert self.guided, 'consigne envoyée hors GUIDED armé'
        self.envois += 1
        self.horizontal = max(self.horizontal, abs(vx), abs(vy))
        if not self.bloque:
            self.z += vz * PAS


def voler(mission, drone, duree, now=0.0):
    """Fait tourner la mission comme main_node ; renvoie (heure de fin, heures des ouvertures du crochet)."""
    ouvertures = []
    for i in range(round(duree / PAS)):
        t = now + i * PAS
        mission.run(drone, t)
        if mission.ouvrir_crochet:
            mission.ouvrir_crochet = False
            ouvertures.append((t, drone.z))
    return now + round(duree / PAS) * PAS, ouvertures


def test_largage_complet():
    d, m = Drone(z=1.6), Largage(Log())
    _, ouvertures = voler(m, d, 30)
    assert m.state == 'TERMINE'
    assert len(ouvertures) == 1 and abs(ouvertures[0][1] - HAUTEUR_LARGAGE) < 0.05   # crochet ouvert une fois
    assert abs(d.z - HAUTEUR_REMONTEE) < 0.05 and d.horizontal == 0.0   # remonté, sans bouger à l'horizontale


def test_crochet_ouvert_drone_immobile():
    d, m = Drone(z=1.6), Largage(Log())
    hauteurs = []
    for i in range(round(30 / PAS)):
        m.run(d, i * PAS)
        hauteurs.append(d.z)
        if m.ouvrir_crochet:
            break
    assert abs(hauteurs[-1] - hauteurs[-2]) < 0.002   # < 4 cm/s à l'ouverture (vitesse fixe de Lyna : 35 cm/s)


def test_monte_si_trop_bas():
    d, m = Drone(z=0.55), Largage(Log())
    _, ouvertures = voler(m, d, 30)
    assert m.state == 'TERMINE' and abs(ouvertures[0][1] - HAUTEUR_LARGAGE) < 0.05
    assert abs(d.z - HAUTEUR_REMONTEE) < 0.05


def test_refuse_si_pose_ou_hors_guided():
    for armed, mode in ((False, 'GUIDED'), (False, 'STABILIZE'), (True, 'LOITER')):
        d, m = Drone(z=0.1 if not armed else 1.5), Largage(Log())
        d.armed, d.mode = armed, mode
        _, ouvertures = voler(m, d, 2)
        assert m.state == 'REFUSE' and not ouvertures and d.envois == 0


def test_echec_si_hauteur_jamais_atteinte():
    d, m = Drone(z=1.6), Largage(Log())
    d.bloque = True
    _, ouvertures = voler(m, d, DELAI_HAUTEUR + 1)
    assert m.state == 'ECHEC' and not ouvertures


def test_echec_si_hauteur_inconnue():
    d, m = Drone(z=1.6), Largage(Log())
    voler(m, d, 0.5)
    d.fiable = False
    _, ouvertures = voler(m, d, DELAI_PERTE + 1, now=0.5)
    assert m.state == 'ECHEC' and not ouvertures


def test_echec_si_pilote_reprend_la_main():
    d, m = Drone(z=1.6), Largage(Log())
    t, _ = voler(m, d, 0.5)
    d.mode = 'LOITER'
    _, ouvertures = voler(m, d, 1, now=t)
    assert m.state == 'ECHEC' and not ouvertures


def test_reset_repart_du_debut():
    d, m = Drone(z=1.6), Largage(Log())
    voler(m, d, 30)
    m.reset()
    assert m.state is None and m.hauteur.cible is None and not m.ouvrir_crochet
    d.z = 1.4
    _, ouvertures = voler(m, d, 30, now=100)
    assert m.state == 'TERMINE' and len(ouvertures) == 1 and abs(d.z - HAUTEUR_REMONTEE) < 0.05


def test_attente_apres_ouverture():
    d, m = Drone(z=1.6), Largage(Log())
    t = 0.0
    while not m.ouvrir_crochet:
        m.run(d, t)
        t += PAS
    ouverture = t - PAS
    m.ouvrir_crochet = False
    while m.state == 'LARGAGE':
        m.run(d, t)
        t += PAS
    assert m.state == 'MONTEE' and t - PAS - ouverture >= DUREE_OUVERTURE - 1e-9


def test_hauteurs_reglables():
    d, m = Drone(z=1.6), Largage(Log(), hauteur_largage=0.9, hauteur_remontee=1.5)
    _, ouvertures = voler(m, d, 30)
    assert m.state == 'TERMINE' and abs(ouvertures[0][1] - 0.9) < 0.05 and abs(d.z - 1.5) < 0.05


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
