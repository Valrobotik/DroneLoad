from ..outils.hauteur import Hauteur

HAUTEUR_LARGAGE = 1.0       # m au-dessus du départ (EKF, get_hauteur), par défaut : paramètre hauteur_largage de drone.yaml
DELAI_HAUTEUR = 30.0        # s pour atteindre une hauteur (descente, remontée), puis ECHEC
STABLE_DUREE = 0.5          # s à la hauteur visée avant de passer à la suite (crochet ouvert drone immobile)
DUREE_OUVERTURE = 1.5       # s : attente après ouverture du crochet pour laisser tomber l'objet


class Largage:
    """Descend (ou monte) à hauteur_largage (paramètre de drone.yaml), ouvre le crochet, puis remonte à la hauteur de départ.

    Commence drone déjà centré sur la cible : seule la hauteur change, la vitesse horizontale demandée est
    nulle (centrage en continu pendant la descente : plus tard). Hauteur de l'EKF par l'outil Hauteur.

    Ouverture du crochet : la mission met ouvrir_crochet à vrai, main_node publie /hook/cmd (seul nœud qui
    publie) et le remet à faux.

    États : DESCENTE -> LARGAGE -> MONTEE -> TERMINE ; REFUSE (pas armé en GUIDED à la demande : rien n'est
    envoyé, crochet fermé) ; ECHEC (hauteur non atteinte en DELAI_HAUTEUR, hauteur inconnue depuis le délai
    de l'outil Hauteur, sortie de GUIDED ou désarmement en cours de mission). REFUSE et ECHEC : stationnaire
    jusqu'à une nouvelle demande de mode ; ECHEC pendant la descente : crochet jamais ouvert.

    Ne bloque jamais : appelée à chaque tick via run(drone, now).
    """

    besoin_position = False

    def __init__(self, log, hauteur=None, hauteur_largage=HAUTEUR_LARGAGE):
        self.log = log
        self.hauteur = hauteur or Hauteur(log)
        self.hauteur_largage = hauteur_largage
        self.reset()

    def reset(self):
        self.state = None
        self.hauteur.oublier()
        self.hauteur_initiale = None
        self.debut = None          # heure du début de la descente ou de la remontée
        self.atteinte = None       # heure depuis laquelle la hauteur visée est tenue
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

    def _tenir(self, drone, now):
        """Envoie la vitesse verticale de l'outil Hauteur ; vrai si la hauteur visée est tenue depuis
        STABLE_DUREE. Passe en ECHEC si l'outil échoue."""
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
        return now - self.atteinte >= STABLE_DUREE

    def _aller_a(self, z, state, now):
        self.hauteur.set_cible(z)
        self.debut = now
        self.atteinte = None
        self._set_state(state)

    def run(self, drone, now):
        if self.state in ('TERMINE', 'ECHEC', 'REFUSE'):
            drone.hover()
            return

        if not drone.guided:
            # Drone posé ou pilote aux commandes : la Pi ne pilote pas (rien ne serait envoyé)
            if self.state is None:
                self.log.warning(f'[LARGAGE] REFUSÉ : drone {"armé" if drone.armed else "désarmé"} en '
                                 f'{drone.mode or "?"}, il doit voler en GUIDED')
                self._set_state('REFUSE')
            else:
                self._echec(drone, f'drone {"armé" if drone.armed else "désarmé"} en {drone.mode or "?"} '
                                   'pendant la mission')
            return

        if self.state is None:
            self.log.info(f'[LARGAGE] demandé à {self.hauteur_largage:.2f} m')
            self._aller_a(self.hauteur_largage, 'DESCENTE', now)

        if self.hauteur_initiale is None:
            # Première hauteur connue : le drone n'a pas encore bougé (vz nulle tant qu'elle est inconnue)
            z = drone.get_hauteur()
            if z is not None:
                self.hauteur_initiale = z
                self.log.info(f'[LARGAGE] hauteur de départ : {z:.2f} m')

        if self.state == 'DESCENTE':
            if self._tenir(drone, now):
                self.ouvrir_crochet = True
                self.crochet_ouvert_at = now
                self._set_state('LARGAGE')
            elif self.state != 'ECHEC' and now - self.debut > DELAI_HAUTEUR:
                self._echec(drone, f'{self.hauteur_largage:.2f} m non atteints en {DELAI_HAUTEUR:.0f} s '
                                   f'(hauteur : {drone.get_hauteur()}), crochet fermé')

        elif self.state == 'LARGAGE':
            self._tenir(drone, now)
            if self.state != 'ECHEC' and now - self.crochet_ouvert_at >= DUREE_OUVERTURE:
                self._aller_a(self.hauteur_initiale, 'MONTEE', now)

        elif self.state == 'MONTEE':
            if self._tenir(drone, now):
                self.log.info(f'[LARGAGE] hauteur de départ retrouvée ({self.hauteur.cible:.2f} m) : terminé')
                self._set_state('TERMINE')
            elif self.state != 'ECHEC' and now - self.debut > DELAI_HAUTEUR:
                self._echec(drone, f'{self.hauteur_initiale:.2f} m non retrouvés en {DELAI_HAUTEUR:.0f} s '
                                   f'(hauteur : {drone.get_hauteur()})')
