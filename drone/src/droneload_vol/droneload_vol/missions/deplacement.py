import math

from .hauteur import Hauteur

GAIN = 1.0   # 1/s : vitesse vers le point = GAIN x distance, plafonnée à vitesse_max (freinage à l'approche)


class Deplacement:
    """Va au point visé (x, y en m, repère map de l'EKF), puis reste en stationnaire.

    z (m au-dessus du départ) facultatif : sans lui, la hauteur actuelle est gardée ; avec lui, ARRIVE veut
    dire point et hauteur atteints (missions/hauteur.py).

    Mission qui a besoin de la position (besoin_position) : main_node ne l'appelle que si
    drone.get_position() est fiable, et la met en pause sinon. Ne bloque jamais.
    """
    besoin_position = True

    def __init__(self, log, vitesse_max=0.5, precision=0.1, hauteur=None):
        self.log = log
        self.vitesse_max = vitesse_max
        self.precision = precision
        self.point = None
        self.hauteur = hauteur or Hauteur(log)
        self.reset()

    def reset(self):
        # États : SANS_POINT -> EN_ROUTE -> ARRIVE, ou ECHEC
        self.state = 'SANS_POINT' if self.point is None else 'EN_ROUTE'
        self.hauteur.reset()

    def set_point(self, x, y, z=None):
        self.point = (float(x), float(y))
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
        x, y = drone.get_position()   # fiable : vérifié par main_node avant l'appel
        dx, dy = self.point[0] - x, self.point[1] - y
        distance = math.hypot(dx, dy)
        hauteur_ok = self.hauteur.cible is None or self.hauteur.state == 'ATTEINTE'
        if distance < self.precision and hauteur_ok:
            if self.state != 'ARRIVE':
                self.log.info(f'[DÉPLACEMENT] arrivé en ({x:.2f}, {y:.2f})')
            self._set_state('ARRIVE')
        elif self.state != 'ARRIVE' or distance >= 2 * self.precision or not hauteur_ok:
            # Petite dérive après l'arrivée : on reste ARRIVE et on corrige sans repartir
            self._set_state('EN_ROUTE')
        if distance < self.precision:
            if vz == 0.0:
                drone.hover()
            else:
                drone.send_velocity_local(0, 0, vz)
            return
        v = min(self.vitesse_max, GAIN * distance)
        drone.send_velocity_local(v * dx / distance, v * dy / distance, vz)
