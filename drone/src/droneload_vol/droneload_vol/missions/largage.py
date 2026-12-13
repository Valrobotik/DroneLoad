from ..outils.hauteur import Hauteur

HAUTEUR_LARGAGE = 0.75      # m (valeur par défaut si non passée depuis drone.yaml)
HAUTEUR_REMONTEE = 1.0      # m (valeur par défaut si non passée depuis drone.yaml)
DELAI_HAUTEUR = 30.0        # s max pour atteindre une hauteur avant ECHEC
STABLE_DUREE = 0.5          # s de maintien à la hauteur cible avant d'ouvrir le crochet
DUREE_OUVERTURE = 1.5       # s d'attente après ouverture du crochet


class Largage:
    """Mission de largage en 3 étapes :
    1. DESCENTE : atteint hauteur_largage et s'y stabilise STABLE_DUREE secondes.
    2. LARGAGE  : demande l'ouverture du crochet (ouvrir_crochet = True) et attend DUREE_OUVERTURE s.
    3. MONTEE   : remonte à hauteur_remontee, puis passe en TERMINE.

    États finaux : TERMINE, REFUSE (pas armé en GUIDED au départ), ECHEC (délai dépassé,
    hauteur perdue ou sortie de GUIDED / désarmement en cours de route).
    """

    besoin_position = False

    def __init__(self, log, hauteur=None, hauteur_largage=HAUTEUR_LARGAGE, hauteur_remontee=HAUTEUR_REMONTEE):
        self.log = log
        self.hauteur = hauteur or Hauteur(log)
        self.hauteur_largage = hauteur_largage
        self.hauteur_remontee = hauteur_remontee
        self.reset()

    def reset(self):
        self.state = None
        self.hauteur.oublier()
        self.debut = None
        self.atteinte = None
        self.crochet_ouvert_at = None
        self.ouvrir_crochet = False

    def _set_state(self, state):
        if state != self.state:
            self.state = state
            self.log.info(f'[LARGAGE] {state}')

    def _echec(self, drone, raison):
        self.log.error(f'[LARGAGE] ÉCHEC : {raison}')
        self._set_state('ECHEC')
        drone.hover()

    def _aller_a(self, z, state, now):
        self.hauteur.set_cible(z)
        self.debut = now
        self.atteinte = None
        self._set_state(state)

    def _tenir_hauteur(self, drone, now):
        """Applique la consigne verticale et renvoie True si la cible est tenue STABLE_DUREE s."""
        vz = self.hauteur.vz(drone, now)
        if self.hauteur.state == 'ECHEC':
            self._echec(drone, 'hauteur inconnue')
            return False

        if vz == 0.0:
            drone.hover()
        else:
            drone.send_velocity_local(0.0, 0.0, vz)

        if self.hauteur.state != 'ATTEINTE':
            self.atteinte = None
            return False

        if self.atteinte is None:
            self.atteinte = now
        return (now - self.atteinte) >= STABLE_DUREE

    def _verifier_guidage(self, drone):
        """Vérifie que le drone est armé en GUIDED ; gère REFUSE au démarrage et ECHEC en vol."""
        if drone.guided:
            return True

        etat_pilote = f'{"armé" if drone.armed else "désarmé"} en {drone.mode or "?"}'
        if self.state is None:
            self.log.warning(f'[LARGAGE] REFUSÉ : drone {etat_pilote} (GUIDED requis)')
            self._set_state('REFUSE')
        else:
            self._echec(drone, f'drone {etat_pilote} pendant la mission')
        return False

    def run(self, drone, now):
        if self.state in ('TERMINE', 'ECHEC', 'REFUSE'):
            drone.hover()
            return

        if not self._verifier_guidage(drone):
            return

        if self.state is None:
            self.log.info(f'[LARGAGE] demandé à {self.hauteur_largage:.2f} m')
            self._aller_a(self.hauteur_largage, 'DESCENTE', now)

        if self.state == 'DESCENTE':
            if self._tenir_hauteur(drone, now):
                self.ouvrir_crochet = True
                self.crochet_ouvert_at = now
                self._set_state('LARGAGE')
            elif self.state != 'ECHEC' and (now - self.debut) > DELAI_HAUTEUR:
                self._echec(
                    drone,
                    f'{self.hauteur_largage:.2f} m non atteints en {DELAI_HAUTEUR:.0f} s '
                    f'(hauteur : {drone.get_hauteur()}), crochet fermé',
                )

        elif self.state == 'LARGAGE':
            self._tenir_hauteur(drone, now)
            if self.state != 'ECHEC' and (now - self.crochet_ouvert_at) >= DUREE_OUVERTURE:
                self._aller_a(self.hauteur_remontee, 'MONTEE', now)

        elif self.state == 'MONTEE':
            if self._tenir_hauteur(drone, now):
                self.log.info(f'[LARGAGE] remonté à {self.hauteur.cible:.2f} m : terminé')
                self._set_state('TERMINE')
            elif self.state != 'ECHEC' and (now - self.debut) > DELAI_HAUTEUR:
                self._echec(
                    drone,
                    f'{self.hauteur_remontee:.2f} m non atteints en {DELAI_HAUTEUR:.0f} s '
                    f'(hauteur : {drone.get_hauteur()})',
                )
