"""Tests de l'outil Obstacles (missions/obstacles.py), seul et branché dans Trajet, sans ROS.

Balayages synthétiques calculés depuis des obstacles ronds placés sur la carte (aucun capteur réel).
Lancement : python3 tests/run.py unitaires (ou python3 -m pytest tests/unitaires, ou python3 <ce fichier>)
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'drone' / 'src' / 'droneload_vol'))   # paquet droneload_vol
from droneload_vol.missions.obstacles import D_SECU, DEMI_COULOIR, VITESSE_AVEUGLE, Obstacles  # noqa: E402
from droneload_vol.missions.trajet import Trajet  # noqa: E402

PAS = 0.05
ANGLES = [math.radians(a) for a in range(-42, 43, 2)]   # champ de 84° vers l'avant, comme une caméra de profondeur


class Log:
    def __init__(self):
        self.messages = []

    def __getattr__(self, nom):
        return lambda m, *a, **k: self.messages.append(m)


class Carte:
    def __init__(self):
        self.points = {}

    def ajouter(self, genre, nom, position, cap=None):
        self.points[(genre, nom)] = position


def balayage(x, y, cap, obstacles):
    """Distances le long de ANGLES depuis (x, y, cap) jusqu'aux cercles (cx, cy, r) ; inf si rien."""
    distances = []
    for a in ANGLES:
        ux, uy = math.cos(cap + a), math.sin(cap + a)
        d = math.inf
        for cx, cy, r in obstacles:
            px, py = cx - x, cy - y
            t = px * ux + py * uy
            h2 = px * px + py * py - t * t
            if t > 0 and h2 < r * r:
                d = min(d, t - math.sqrt(r * r - h2))
        distances.append(d)
    return distances


class Drone:
    def __init__(self, obstacles, x=0.0, y=0.0, cap=0.0):
        self.x, self.y, self.cap = x, y, cap
        self.obstacles = obstacles

    def get_position(self):
        return self.x, self.y

    def get_cap(self):
        return self.cap

    def appliquer(self, vx, vy, yaw_rate):
        self.x += vx * PAS
        self.y += vy * PAS
        if yaw_rate is not None:
            self.cap += yaw_rate * PAS

    def distance_min(self):
        return min(math.hypot(self.x - cx, self.y - cy) - r for cx, cy, r in self.obstacles)


def voler(trajet, outil, drone, duree, now=0.0):
    for i in range(round(duree / PAS)):
        t = now + i * PAS
        outil.mettre_a_jour(ANGLES, balayage(drone.x, drone.y, drone.cap, drone.obstacles), t)
        drone.appliquer(*trajet.commande(drone, t))
        yield t


def test_inactif_sans_effet():
    o = Obstacles(Log())
    o.mettre_a_jour([0.0], [0.5], 0)
    assert o.limiter(0.5, 0.0, 0.0, 0) == (0.5, 0.0) and o.state == 'INACTIF'


def test_arret_et_freinage_devant_un_mur():
    o = Obstacles(Log(), actif=True)
    o.mettre_a_jour(ANGLES, balayage(0, 0, 0, [(3.0, 0.0, 0.2)]), 0)        # obstacle à 2,8 m devant
    vx, _ = o.limiter(0.5, 0.0, 0.0, 0)
    assert vx == 0.5 and o.state == 'LIBRE'
    o.mettre_a_jour(ANGLES, balayage(1.6, 0, 0, [(3.0, 0.0, 0.2)]), 0.1)    # 1,2 m
    vx, _ = o.limiter(0.5, 0.0, 0.0, 0.1)
    assert 0 < vx < 0.5 and o.state == 'FREINAGE'
    o.mettre_a_jour(ANGLES, balayage(2.1, 0, 0, [(3.0, 0.0, 0.2)]), 0.2)    # 0,7 m < D_SECU
    assert o.limiter(0.5, 0.0, 0.0, 0.2) == (0.0, 0.0) and o.state == 'ARRET'
    assert o.limiter(-0.5, 0.0, 0.0, 0.2) == (-0.5, 0.0)                    # recul permis


def test_obstacle_sur_le_cote_ignore():
    o = Obstacles(Log(), actif=True)
    o.mettre_a_jour(ANGLES, balayage(0, 0, 0, [(1.0, 1.0, 0.2)]), 0)       # à gauche, hors du couloir
    assert o.limiter(0.5, 0.0, 0.0, 0) == (0.5, 0.0)


def test_cap_du_drone_pris_en_compte():
    o = Obstacles(Log(), actif=True)
    o.mettre_a_jour(ANGLES, balayage(0, 0, math.pi / 2, [(0.0, 1.0, 0.2)]), 0)   # devant le drone tourné de 90°
    assert o.limiter(0.0, 0.5, math.pi / 2, 0) == (0.0, 0.0)                # vers +y de la carte : bloqué
    assert o.limiter(0.5, 0.0, math.pi / 2, 0) == (0.5, 0.0)                # vers +x : libre


def test_aveugle():
    o = Obstacles(Log(), actif=True)
    vx, vy = o.limiter(0.5, 0.0, 0.0, 0)
    assert o.state == 'AVEUGLE' and abs(vx - VITESSE_AVEUGLE) < 1e-9 and vy == 0
    o.mettre_a_jour(ANGLES, balayage(0, 0, 0, []), 0)
    o.limiter(0.5, 0.0, 0.0, 1.0)                                          # balayage trop vieux
    assert o.state == 'AVEUGLE'


def test_detour_cote_libre():
    o = Obstacles(Log(), actif=True)
    obstacles = [(1.5, 0.0, 0.3), (1.5, -1.2, 0.3)]                         # devant et à droite
    o.mettre_a_jour(ANGLES, balayage(0, 0, 0, obstacles), 0)
    (x, y), cote = o.detour((0.0, 0.0), 0.0, 0.0, 3.0, 0)
    assert cote == 1 and 0.9 < y < 1.3 and abs(x) < 1e-9                    # par la gauche, juste assez


def test_trajet_contourne_et_arrive():
    """Mur de 1 m de large en travers de la route : arrêt avant, détours, arrivée sans s'en approcher."""
    mur = [(2.0, y / 10, 0.1) for y in range(-5, 6)]
    log, carte = Log(), Carte()
    outil = Obstacles(log, actif=True, carte=carte)
    trajet = Trajet(log, vitesse_max=0.5, obstacles=outil)
    d = Drone(mur)
    trajet.aller_a(4.0, 0.0)
    marge = math.inf
    for _ in voler(trajet, outil, d, 60):
        marge = min(marge, d.distance_min())
        if trajet.state == 'ARRIVE':
            break
    assert trajet.state == 'ARRIVE' and math.hypot(d.x - 4.0, d.y) < 0.1
    # Passé à côté avec la marge du couloir, moins ~10 cm : la face de l'obstacle la plus proche de la route
    # n'est pas toujours celle que voit le capteur
    assert marge > DEMI_COULOIR - 0.15
    assert any('détour' in m for m in log.messages)
    assert any(g == 'obstacle' for g, _ in carte.points)                    # mur enregistré pour le retour


def test_trajet_bloque_des_deux_cotes():
    """Cul-de-sac : ECHEC au lieu de forcer."""
    impasse = ([(1.5, y / 10, 0.1) for y in range(-20, 21)]
               + [(x / 10, 1.6, 0.1) for x in range(-10, 16)] + [(x / 10, -1.6, 0.1) for x in range(-10, 16)])
    log = Log()
    outil = Obstacles(log, actif=True)
    trajet = Trajet(log, obstacles=outil)
    d = Drone(impasse)
    trajet.aller_a(4.0, 0.0)
    for _ in voler(trajet, outil, d, 30):
        if trajet.state == 'ECHEC':
            break
    assert trajet.state == 'ECHEC' and d.distance_min() > D_SECU - 0.15


if __name__ == '__main__':
    for nom, test in list(globals().items()):
        if nom.startswith('test_'):
            test()
            print(f'[OK] {nom}')
