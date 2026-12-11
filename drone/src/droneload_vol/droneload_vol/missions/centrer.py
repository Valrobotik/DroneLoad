"""Outil Centrer : centrage sur une cible vue par une caméra, utilisé par les missions (ce n'est pas un mode).

Calcule le point où placer le drone et, pour la caméra avant, le cap à prendre ; n'envoie rien. La cible est
un point du repère de l'EKF (map), déjà converti depuis l'image (carte_client : arucos_vus, images_vues ;
reperes.point_map pour la future caméra avant) : viser un point fixe de la carte plutôt qu'une erreur en
pixels évite que le retard de la vision fasse osciller le drone.

    if vue is not None:
        centrer.voir(vue['position'], now)            # caméra avant : voir(position, now, normale)
    point = centrer.commande(drone, now)
    if point is not None and centrer.doit_viser(trajet):
        trajet.aller_a(*point)
    vx, vy, yaw_rate = trajet.commande(drone, now)
    yaw = centrer.yaw_rate(drone)                      # None (caméra sol) : celui de Trajet
    drone.send_velocity_local(vx, vy, hauteur.vz(drone, now), yaw if yaw is not None else yaw_rate)

Caméras :
- 'sol' : place point_drone (le crochet : avant, gauche en m dans le repère du drone) à la verticale de la cible,
  sans imposer de cap ; la hauteur reste celle de la mission (outil Hauteur).
- 'avant' : place point_drone (la caméra avant) à distance de la cible, sur sa normale horizontale (face vue,
  ex. ArUco de fenêtre ou Fenetre.depuis_aruco), du côté où se trouve le drone, et tourne le drone face à la
  cible. Sans normale : sur la droite cible-drone. Hauteur : la mission corrige avec
  hauteur.corriger(ecart_vertical(...), drone.hauteur_image(reception), now).

Mesures lissées (part POIDS_ANCIEN de l'ancienne) ; une mesure à plus d'ECART_REJET est rejetée, sauf si
REJETS_REPRISE mesures de suite sont d'accord entre elles (la cible a vraiment bougé, ou la première était
fausse). cible(position, cap) : cible connue d'avance (point de la carte), approchée sans la voir ; la
première mesure la remplace.

États : SANS_CIBLE, APPROCHE, CENTRE (à tolerance près, et à TOLERANCE_CAP près en caméra avant, avec une
mesure récente, tenu duree_centre ; quitté au-delà de REPRISE x tolerance), PERDU (aucune mesure depuis
delai_perte : la consigne reste le dernier point, la mission décide de chercher ou d'abandonner).
Ne bloque jamais.
"""
import math

from ..reperes import point_map
from .trajet import GAIN_CAP, ROTATION_MAX, ecart_angle

POIDS_ANCIEN = 0.6      # lissage des mesures : part de l'ancienne position
ECART_REJET = 0.5       # m : mesure plus loin de la cible rejetée
REJETS_REPRISE = 5      # mesures rejetées de suite et d'accord entre elles : elles remplacent la cible
TOLERANCE_CAP = math.radians(5)   # caméra avant : écart de cap pour être centré
REPRISE = 2.0           # CENTRE quitté au-delà de REPRISE x tolerance (ou x TOLERANCE_CAP)
DEPLACEMENT_MIN = 0.05  # m : nouveau point donné à Trajet seulement s'il a bougé de plus (doit_viser)
NORMALE_MIN = 0.5       # composante horizontale minimale d'une normale (sinon ignorée : face presque à plat)


def ecart_vertical(pose, camera, position):
    """Caméra avant : montée (m) pour mettre la caméra à la hauteur de position (repère map), avec la pose du
    drone au moment de l'image et la reperes.Camera ; pour hauteur.corriger."""
    return position[2] - point_map(pose, camera, (0.0, 0.0, 0.0))[2]


def _horizontale(normale):
    """Normale ramenée à l'horizontale et normée, None si absente ou presque verticale."""
    if normale is None:
        return None
    nx, ny = float(normale[0]), float(normale[1])
    norme = math.hypot(nx, ny)
    if not math.isfinite(norme) or norme < NORMALE_MIN * math.sqrt(sum(float(v) ** 2 for v in normale)):
        return None
    return nx / norme, ny / norme


class Centrer:
    def __init__(self, log, camera='sol', point_drone=(0.0, 0.0), tolerance=0.10, duree_centre=1.0,
                 delai_perte=2.0, distance=1.0):
        if camera not in ('sol', 'avant'):
            raise ValueError(f'caméra inconnue : {camera}')
        self.log = log
        self.camera = camera
        self.point_drone = (float(point_drone[0]), float(point_drone[1]))
        self.tolerance = tolerance
        self.duree_centre = duree_centre
        self.delai_perte = delai_perte
        self.distance = distance
        self.oublier()

    # --- Consignes ---
    def oublier(self):
        """Plus de cible."""
        self.position = None       # cible lissée (x, y, z), repère map
        self.normale = None        # normale horizontale unitaire (nx, ny) de la face vue, ou None
        self.derniere_mesure = None
        self._rejets = []
        self.reset()

    def reset(self):
        """Remise à zéro de l'état (nouvelle demande de mode) ; la cible est gardée."""
        self.state = 'SANS_CIBLE' if self.position is None else 'APPROCHE'
        self.debut_centre = None
        self.point = None          # dernier point calculé pour le drone
        self.cap = None            # cap visé (caméra avant), None : libre
        self._vise = None          # dernier point donné à Trajet (doit_viser)

    def set_distance(self, distance):
        """Caméra avant : distance (m) entre la caméra et la cible."""
        self.distance = float(distance)

    def cible(self, position, cap=None):
        """Cible connue d'avance (point de la carte, cap de sa normale ou None) ; remplace la précédente."""
        p = self._point(position)
        if p is None:
            return False
        self.position = p
        self.normale = None if cap is None else (math.cos(cap), math.sin(cap))
        self.derniere_mesure = None
        self._rejets = []
        self.debut_centre = None
        if self.state == 'SANS_CIBLE':
            self._set_state('APPROCHE')
        return True

    def voir(self, position, now, normale=None):
        """Une mesure de la cible (repère map) ; normale : normale de la face vue (caméra avant). Vrai si
        prise en compte."""
        p = self._point(position)
        if p is None:
            return False
        n = _horizontale(normale)
        if self.position is None or self.derniere_mesure is None:
            pass   # première mesure (ou cible de la carte) : prise telle quelle
        elif math.hypot(p[0] - self.position[0], p[1] - self.position[1]) <= ECART_REJET:
            p = tuple(POIDS_ANCIEN * a + (1 - POIDS_ANCIEN) * b for a, b in zip(self.position, p))
            if n is not None and self.normale is not None:
                # Même sens que l'ancienne avant la moyenne (une normale d'ArUco peut basculer)
                if n[0] * self.normale[0] + n[1] * self.normale[1] < 0:
                    n = (-n[0], -n[1])
                n = _horizontale(tuple(POIDS_ANCIEN * a + (1 - POIDS_ANCIEN) * b for a, b in zip(self.normale, n)))
        else:
            self._rejets = (self._rejets + [p])[-REJETS_REPRISE:]
            xs, ys = [r[0] for r in self._rejets], [r[1] for r in self._rejets]
            if len(self._rejets) < REJETS_REPRISE or max(xs) - min(xs) > ECART_REJET or max(ys) - min(ys) > ECART_REJET:
                return False
            p = tuple(sum(r[i] for r in self._rejets) / REJETS_REPRISE for i in range(3))
            self.log.warning(f'[CENTRER] {REJETS_REPRISE} mesures de suite loin de la cible : nouvelle cible')
        self._rejets = []
        self.position = p
        if n is not None:
            self.normale = n
        self.derniere_mesure = now
        return True

    def age_mesure(self, now):
        """Âge (s) de la dernière mesure prise en compte, None s'il n'y en a pas eu."""
        return None if self.derniere_mesure is None else now - self.derniere_mesure

    # --- Calcul ---
    def commande(self, drone, now):
        """Point (x, y) où mettre le drone (repère map), ou None (pas de cible, position ou cap inconnus :
        la mission tient le stationnaire). Met l'état à jour : à appeler à chaque tick."""
        if self.position is None:
            self._set_state('SANS_CIBLE')
            return None
        position, cap = drone.get_position(), drone.get_cap()
        if position is None:
            return None
        tx, ty = self.position[0], self.position[1]
        if self.camera == 'sol':
            vise, cap_vise = (tx, ty), None
        else:
            n = self.normale
            if n is None:   # sur la droite cible-drone
                d = math.hypot(position[0] - tx, position[1] - ty)
                n = ((position[0] - tx) / d, (position[1] - ty) / d) if d > 1e-3 else None
            elif (position[0] - tx) * n[0] + (position[1] - ty) * n[1] < 0:
                n = (-n[0], -n[1])   # face du côté du drone
            if n is None:
                return None
            vise = (tx + self.distance * n[0], ty + self.distance * n[1])
            cap_vise = math.atan2(-n[1], -n[0])
        # point_drone (crochet, caméra) sur le point visé, avec le cap visé ou, à défaut, l'actuel
        fx, fy = self.point_drone
        if fx or fy:
            c = cap_vise if cap_vise is not None else cap
            if c is None:
                return None
            vise = (vise[0] - (fx * math.cos(c) - fy * math.sin(c)), vise[1] - (fx * math.sin(c) + fy * math.cos(c)))
        self.point, self.cap = vise, cap_vise
        self._juger(position, cap, now)
        return vise

    def doit_viser(self, trajet):
        """Vrai si le point a bougé de plus de DEPLACEMENT_MIN depuis le dernier donné à Trajet (ou si Trajet
        vise autre chose) : évite de relancer Trajet à chaque petite variation de la mesure."""
        if self.point is None:
            return False
        if (self._vise is None or trajet.destination != self._vise
                or math.hypot(self.point[0] - self._vise[0], self.point[1] - self._vise[1]) > DEPLACEMENT_MIN):
            self._vise = self.point
            return True
        return False

    def yaw_rate(self, drone):
        """Vitesse de rotation (rad/s, ENU) vers le cap visé ; None sans cap visé (caméra sol)."""
        if self.cap is None:
            return None
        cap = drone.get_cap()
        if cap is None:
            return 0.0
        return max(-ROTATION_MAX, min(ROTATION_MAX, GAIN_CAP * ecart_angle(self.cap, cap)))

    def _juger(self, position, cap, now):
        if self.derniere_mesure is None:   # cible de la carte, pas encore vue
            self.debut_centre = None
            self._set_state('APPROCHE')
            return
        if now - self.derniere_mesure > self.delai_perte:
            if self.state != 'PERDU':
                self.log.warning(f'[CENTRER] cible plus vue depuis {self.delai_perte:.0f} s')
            self.debut_centre = None
            self._set_state('PERDU')
            return
        ecart = math.hypot(position[0] - self.point[0], position[1] - self.point[1])
        if self.cap is None:
            ecart_cap = 0.0
        else:
            ecart_cap = math.inf if cap is None else abs(ecart_angle(self.cap, cap))
        if self.state == 'CENTRE' and ecart <= REPRISE * self.tolerance and ecart_cap <= REPRISE * TOLERANCE_CAP:
            return
        if ecart < self.tolerance and ecart_cap < TOLERANCE_CAP:
            if self.debut_centre is None:
                self.debut_centre = now
            if now - self.debut_centre >= self.duree_centre:
                self._set_state('CENTRE')
                return
        else:
            self.debut_centre = None
        self._set_state('APPROCHE')

    def _point(self, position):
        p = tuple(float(v) for v in position)
        if len(p) == 2:
            p += (0.0,)
        if len(p) != 3 or not all(math.isfinite(v) for v in p):
            return None
        return p

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.log.info(f'[CENTRER] {state}')
