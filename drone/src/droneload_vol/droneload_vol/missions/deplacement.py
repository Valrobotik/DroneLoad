from ..outils.hauteur import Hauteur
from ..outils.trajet import Trajet


class Deplacement:
    """Mode deplacement : va au point visé (x, y en m, repère map de l'EKF), puis reste en stationnaire.
    Sert au pilotage point par point depuis le dashboard (set_point) et aux tests ; assemble les outils
    Trajet (horizontal) et Hauteur (vertical).

    z (m au-dessus du départ) facultatif : sans lui, la hauteur actuelle est gardée ; avec lui, ARRIVE veut
    dire point et hauteur atteints (outils/hauteur.py).

    Mission qui a besoin de la position (besoin_position) : main_node ne l'appelle que si
    drone.get_position() est fiable, et la met en pause sinon. Ne bloque jamais.
    """
    besoin_position = True

    def __init__(self, log, vitesse_max=0.5, precision=0.1, hauteur=None, obstacles=None):
        self.log = log
        self.trajet = Trajet(log, vitesse_max, precision, obstacles=obstacles)
        self.hauteur = hauteur or Hauteur(log)
        self.reset()

    @property
    def point(self):
        return self.trajet.destination

    @property
    def vitesse_max(self):
        return self.trajet.vitesse_max

    @vitesse_max.setter
    def vitesse_max(self, v):
        self.trajet.vitesse_max = v

    @property
    def precision(self):
        return self.trajet.precision

    def reset(self):
        # États : SANS_POINT -> EN_ROUTE -> ARRIVE, ou ECHEC
        self.state = 'SANS_POINT' if self.point is None else 'EN_ROUTE'
        self.trajet.reset()
        self.hauteur.reset()

    def oublier(self):
        """Plus de point ni de hauteur visés."""
        self.trajet.oublier()
        self.hauteur.oublier()
        self.reset()

    def set_point(self, x, y, z=None):
        self.trajet.oublier()   # un point renvoyé, même identique, repart de zéro
        self.trajet.aller_a(x, y)
        self.hauteur.oublier()
        if z is not None:
            self.hauteur.set_cible(z)

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.log.info(f'[DÉPLACEMENT] {state}')

    def run(self, drone, now):
        if self.point is None:
            self._set_state('SANS_POINT')
            drone.hover()
            return
        if self.state == 'ECHEC':
            drone.hover()
            return
        vz = self.hauteur.vz(drone, now)
        if self.hauteur.state in ('HAUTEUR_INCONNUE', 'ECHEC'):
            # Hauteur inconnue : stationnaire (tenu par la Pixhawk) ; une perte courte ne fait pas échouer la mission
            if self.hauteur.state == 'ECHEC':
                self._set_state('ECHEC')
            drone.hover()
            return
        vx, vy, yaw_rate = self.trajet.commande(drone, now)
        if self.trajet.state == 'ECHEC':
            self._set_state('ECHEC')
            drone.hover()
            return
        hauteur_ok = self.hauteur.cible is None or self.hauteur.state == 'ATTEINTE'
        if self.trajet.state == 'ARRIVE' and hauteur_ok:
            self._set_state('ARRIVE')
        elif self.state != 'ARRIVE' or not hauteur_ok:
            self._set_state('EN_ROUTE')
        if vx == 0.0 and vy == 0.0 and vz == 0.0 and not yaw_rate:
            drone.hover()
        elif yaw_rate is None:
            drone.send_velocity_local(vx, vy, vz)
        else:
            drone.send_velocity_local(vx, vy, vz, yaw_rate)
