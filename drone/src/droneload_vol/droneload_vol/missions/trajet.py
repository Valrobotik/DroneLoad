"""Outil de déplacement horizontal, utilisé par les missions (ce n'est pas un mode).

Calcule la vitesse horizontale et, si demandé, la vitesse de rotation ; n'envoie rien. La mission assemble
et envoie une seule fois par tick :

    vx, vy, yaw_rate = trajet.commande(drone, now)
    drone.send_velocity_local(vx, vy, hauteur.vz(drone, now), yaw_rate)

Consignes (la dernière remplace la précédente) :
- aller_a(x, y) : point absolu du repère de l'EKF (zone connue, point d'approche de la fenêtre, retour) ;
- decaler(drone, dx, dy, repere) : distance relative, convertie tout de suite en point absolu (traverser
  la fenêtre, se recentrer sur ce que voit la caméra) ; une pause de la mission ne la fausse donc pas ;
- vitesse(vx, vy, repere, duree) : vitesse imposée, pour un asservissement sur une mesure (ArUco, ligne,
  robot) que la mission renouvelle à chaque tick ; duree : s'arrête seule (ARRIVE) au bout de duree.
repere : 'drone' (x vers l'avant, y vers la gauche) ou 'carte' (repère de l'EKF, ENU).

Couche 2 de l'évitement (orienter, forcée si les obstacles sont actifs) : vers un point, le drone tourne
vers sa direction de marche, et va au plus à VITESSE_AVEUGLE tant que son cap en est loin (caméra avant
fixe). Couches 1 et 3 : outil Obstacles (limiteur, détours par des points intermédiaires).

États : SANS_CONSIGNE, EN_ROUTE, ARRIVE, ECHEC (cap inconnu alors qu'il est nécessaire, détours épuisés).
Ne bloque jamais.
"""
import math

GAIN = 1.0              # 1/s : vitesse vers le point = GAIN x distance, plafonnée à vitesse_max (freinage)
GAIN_CAP = 1.5          # 1/s : vitesse de rotation = GAIN_CAP x écart de cap
ROTATION_MAX = 0.8      # rad/s
CAP_AVEUGLE = math.radians(30)   # écart de cap au-delà duquel la caméra avant ne voit pas la route
VITESSE_AVEUGLE = 0.2   # m/s tant que l'écart de cap dépasse CAP_AVEUGLE
DISTANCE_ORIENTATION = 0.3   # m : plus près du point, le cap ne bouge plus (direction instable)
PRECISION_DETOUR = 0.2  # m : point de détour atteint
DETOURS_MAX = 4         # détours de suite vers une même destination avant l'échec


def ecart_angle(a, b):
    """a - b ramené dans [-pi, pi]."""
    return (a - b + math.pi) % (2 * math.pi) - math.pi


class Trajet:
    def __init__(self, log, vitesse_max=0.5, precision=0.1, orienter=False, obstacles=None):
        self.log = log
        self.vitesse_max = vitesse_max
        self.precision = precision
        self.orienter = orienter
        self.obstacles = obstacles
        self.oublier()

    # --- Consignes ---
    def oublier(self):
        """Plus de consigne."""
        self.consigne = None
        self.detours = []
        self.reset()

    def reset(self):
        """Remise à zéro de l'état (nouvelle demande de mode) ; la consigne est gardée."""
        self.state = 'SANS_CONSIGNE' if self.consigne is None else 'EN_ROUTE'
        self.debut = None          # heure du premier tick d'une consigne de vitesse
        self.nb_detours = 0
        self.cote_detour = None    # côté des détours vers la destination actuelle
        if self.obstacles is not None:
            self.obstacles.reset()

    def aller_a(self, x, y):
        """Point absolu ; le même point redemandé ne change rien (état et détours gardés)."""
        point = (float(x), float(y))
        if point != self.destination:
            self._nouvelle(('point', point))

    def decaler(self, drone, dx, dy, repere='drone'):
        """Point à (dx, dy) de la position actuelle ; faux (consigne inchangée) si position ou cap inconnus."""
        position = drone.get_position()
        if position is None:
            return False
        if repere == 'drone':
            cap = drone.get_cap()
            if cap is None:
                return False
            dx, dy = dx * math.cos(cap) - dy * math.sin(cap), dx * math.sin(cap) + dy * math.cos(cap)
        self.aller_a(position[0] + dx, position[1] + dy)
        return True

    def vitesse(self, vx, vy, repere='drone', duree=None):
        """Vitesse imposée. Renouvelée à chaque tick avec le même repère et la même durée (asservissement) :
        chrono et état gardés."""
        consigne = ('vitesse', (float(vx), float(vy)), repere, duree)
        if (self.consigne is not None and self.consigne[0] == 'vitesse' and self.consigne[2:] == consigne[2:]
                and self.state != 'ECHEC'):
            self.consigne = consigne
        else:
            self._nouvelle(consigne)

    @property
    def destination(self):
        """Point visé (x, y), None pour une consigne de vitesse ou sans consigne."""
        return self.consigne[1] if self.consigne is not None and self.consigne[0] == 'point' else None

    def _nouvelle(self, consigne):
        self.consigne = consigne
        self.detours = []
        self.reset()

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.log.info(f'[TRAJET] {state}')

    # --- Calcul ---
    def commande(self, drone, now):
        """(vx, vy, yaw_rate) à envoyer : m/s dans le repère de l'EKF, rad/s ou None (cap libre)."""
        if self.consigne is None:
            self._set_state('SANS_CONSIGNE')
            return 0.0, 0.0, None
        if self.state == 'ECHEC':
            return 0.0, 0.0, None
        if self.consigne[0] == 'vitesse':
            return self._commande_vitesse(drone, now)
        return self._commande_point(drone, now)

    def _actif(self):
        return self.obstacles is not None and self.obstacles.actif

    def _commande_vitesse(self, drone, now):
        _, (vx, vy), repere, duree = self.consigne
        if self.debut is None:
            self.debut = now
        if duree is not None and now - self.debut >= duree:
            self._set_state('ARRIVE')
            return 0.0, 0.0, None
        self._set_state('EN_ROUTE')
        cap = drone.get_cap() if repere == 'drone' or self._actif() else None
        if cap is None and (repere == 'drone' or self._actif()):
            self.log.error('[TRAJET] cap inconnu : arrêt')
            self._set_state('ECHEC')
            return 0.0, 0.0, None
        if repere == 'drone':
            vx, vy = vx * math.cos(cap) - vy * math.sin(cap), vx * math.sin(cap) + vy * math.cos(cap)
        v = math.hypot(vx, vy)
        if v > self.vitesse_max:
            vx, vy = vx * self.vitesse_max / v, vy * self.vitesse_max / v
        if self._actif():
            position = drone.get_position()
            if position is not None:
                self.obstacles.enregistrer(position, cap, now)
            vx, vy = self.obstacles.limiter(vx, vy, cap, now)
        return vx, vy, None

    def _commande_point(self, drone, now):
        position = drone.get_position()
        if position is None:   # main_node met en pause les missions qui ont besoin de la position
            return 0.0, 0.0, None
        x, y = position
        destination = self.consigne[1]
        cible = self.detours[0] if self.detours else destination
        dx, dy = cible[0] - x, cible[1] - y
        distance = math.hypot(dx, dy)
        if self.detours and distance < PRECISION_DETOUR:
            self.detours.pop(0)
            return self._commande_point(drone, now)

        orienter = self.orienter or self._actif()
        cap = drone.get_cap() if orienter else None
        if orienter and cap is None:
            self.log.error('[TRAJET] cap inconnu : arrêt')
            self._set_state('ECHEC')
            return 0.0, 0.0, None
        if self._actif():
            self.obstacles.enregistrer(position, cap, now)

        if not self.detours:
            if distance < self.precision:
                if self.state != 'ARRIVE':
                    self.log.info(f'[TRAJET] arrivé en ({x:.2f}, {y:.2f})')
                self._set_state('ARRIVE')
                self.nb_detours, self.cote_detour = 0, None
                return 0.0, 0.0, (0.0 if orienter else None)
            if self.state != 'ARRIVE' or distance >= 2 * self.precision:
                # Petite dérive après l'arrivée : on reste ARRIVE et on corrige sans repartir
                self._set_state('EN_ROUTE')
        else:
            self._set_state('EN_ROUTE')

        v = min(self.vitesse_max, GAIN * distance)
        yaw_rate = None
        if orienter:
            yaw_rate = 0.0
            if distance > DISTANCE_ORIENTATION:
                ecart = ecart_angle(math.atan2(dy, dx), cap)
                yaw_rate = max(-ROTATION_MAX, min(ROTATION_MAX, GAIN_CAP * ecart))
                if abs(ecart) > CAP_AVEUGLE:
                    v = min(v, VITESSE_AVEUGLE)
        vx, vy = v * dx / distance, v * dy / distance

        if self._actif():
            vx, vy = self.obstacles.limiter(vx, vy, cap, now)
            if self.obstacles.bloque(now):
                self._detour(position, cap, math.atan2(dy, dx), distance, now)
        return vx, vy, yaw_rate

    def _detour(self, position, cap, direction, horizon, now):
        if self.nb_detours >= DETOURS_MAX:
            self.log.error(f'[TRAJET] ÉCHEC : toujours bloqué après {DETOURS_MAX} détours')
            self._set_state('ECHEC')
            return
        resultat = self.obstacles.detour(position, cap, direction, horizon, now, self.cote_detour)
        if resultat is None:
            self.log.error('[TRAJET] ÉCHEC : bloqué, aucun détour possible')
            self._set_state('ECHEC')
            return
        point, self.cote_detour = resultat
        self.nb_detours += 1
        self.detours.insert(0, point)
