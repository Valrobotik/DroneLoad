from std_msgs.msg import Bool

ALTITUDE_LARGAGE = 1.0      # m : altitude cible pour le largage
TOLERANCE_ALT = 0.08        # m : marge acceptable autour de la cible
VITESSE_DESCENTE = 0.35     # m/s (appliquée avec signe négatif en ENU)
VITESSE_MONTEE = 0.35       # m/s (appliquée avec signe positif en ENU)
DUREE_OUVERTURE = 1.5       # s : attente après ouverture du crochet pour laisser tomber l'objet
HAUTEUR_DELAI = 2.0         # s : tolérance avant échec si la hauteur lidar disparaît


class Largage:
    """Descend à 1,0 m, ouvre le crochet (/hook/cmd = True), puis remonte à l'altitude initiale.

    Ne bloque jamais : appelée à chaque tick via run(drone, now).
    """

    besoin_position = False

    def __init__(self, log, hook_pub):
        self.log = log
        self.hook_pub = hook_pub
        self.reset()

    def reset(self):
        # États : DESCENTE -> LARGAGE -> MONTEE -> TERMINE (ou ECHEC)
        self.state = 'DESCENTE'
        self.alt_initiale = None
        self.hauteur_perdue = None
        self.crochet_ouvert_at = None

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.log.info(f'[LARGAGE] {state}')

    def _lire_alt_ou_attendre(self, drone, now):
        alt = drone.get_current_alt_brute()
        if alt is None:
            if self.hauteur_perdue is None:
                self.hauteur_perdue = now
                self.log.warning('[LARGAGE] hauteur lidar inconnue : stationnaire')
            elif now - self.hauteur_perdue > HAUTEUR_DELAI:
                self.log.error(
                    f'[LARGAGE] ÉCHEC : hauteur lidar inconnue depuis {HAUTEUR_DELAI:.0f} s'
                )
                self._set_state('ECHEC')
            drone.hover()
            return None
        self.hauteur_perdue = None
        return alt

    def run(self, drone, now):
        if self.state in ('TERMINE', 'ECHEC'):
            drone.hover()
            return

        alt = self._lire_alt_ou_attendre(drone, now)
        if alt is None:
            return

        if self.alt_initiale is None:
            self.alt_initiale = alt
            self.log.info(f'[LARGAGE] Altitude initiale mémorisée : {self.alt_initiale:.2f} m')

        if self.state == 'DESCENTE':
            ecart = alt - ALTITUDE_LARGAGE
            if abs(ecart) <= TOLERANCE_ALT:
                drone.hover()
                self.hook_pub.publish(Bool(data=True))
                self.crochet_ouvert_at = now
                self.log.info('[LARGAGE] Commande ouverture crochet envoyée (/hook/cmd = True)')
                self._set_state('LARGAGE')
                return

            if ecart > 0:
                drone.send_velocity_local(0.0, 0.0, -VITESSE_DESCENTE)
            else:
                drone.send_velocity_local(0.0, 0.0, VITESSE_MONTEE)
            return

        if self.state == 'LARGAGE':
            drone.hover()
            if self.crochet_ouvert_at is not None and (now - self.crochet_ouvert_at) >= DUREE_OUVERTURE:
                self._set_state('MONTEE')
            return

        if self.state == 'MONTEE':
            ecart = self.alt_initiale - alt
            if abs(ecart) <= TOLERANCE_ALT:
                drone.hover()
                self.log.info(f'[LARGAGE] Altitude initiale atteinte ({alt:.2f} m) : terminé')
                self._set_state('TERMINE')
                return

            if ecart > 0:
                drone.send_velocity_local(0.0, 0.0, VITESSE_MONTEE)
            else:
                drone.send_velocity_local(0.0, 0.0, -VITESSE_DESCENTE)
