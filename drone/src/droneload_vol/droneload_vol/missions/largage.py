from ..outils.hauteur import Hauteur

HAUTEUR_LARGAGE = 0.75      # m au-dessus du départ (EKF)
HAUTEUR_REMONTEE = 1.0      # m (hauteur de vol après le largage)
DELAI_HAUTEUR = 30.0        # s pour atteindre une hauteur avant ECHEC
STABLE_DUREE = 0.5          # s à la hauteur visée avant d'ouvrir le crochet
DUREE_OUVERTURE = 1.5       # s : attente après ouverture du crochet


class Largage:
    """Centre sur la cible au début, descend à hauteur_largage en centrant tant que la cible est
    visible en entier, ouvre le crochet, puis remonte à hauteur_remontee.

    États : CENTRAGE_INIT -> DESCENTE -> LARGAGE -> MONTEE -> TERMINE ; REFUSE ; ECHEC.
    """

    besoin_position = False

    def __init__(self, log, hauteur=None, carte=None, centrer=None, trajet=None,
                 classe_cible=None, hauteur_largage=HAUTEUR_LARGAGE, hauteur_remontee=HAUTEUR_REMONTEE):
        self.log = log
        self.hauteur = hauteur or Hauteur(log)
        self.carte = carte
        self.centrer = centrer
        self.trajet = trajet
        self.classe_cible = classe_cible
        self.hauteur_largage = hauteur_largage
        self.hauteur_remontee = hauteur_remontee
        self.reset()

    def reset(self):
        self.state = None
        self.hauteur.oublier()
        if self.centrer is not None:
            self.centrer.reset()
        if self.trajet is not None:
            self.trajet.reset()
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

    def _cible_vue(self):
        """Retourne la détection cible depuis la carte, ou None."""
        if self.carte is None:
            return None
        vues = self.carte.images_vues()
        if not vues:
            return None
        if self.classe_cible:
            for v in vues:
                if v.get('classe') == self.classe_cible:
                    return v
            return None
        return vues[0]

    def _visible_en_entier(self, vue):
        """Critère 'visible en entier' : à affiner selon ta règle (bords image, confiance, etc.)."""
        return vue is not None and vue.get('position') is not None

    def _vitesses_xy(self, drone, now):
        """Calcule (vx, vy) via Centrer + Trajet si la cible est visible en entier ; (0.0, 0.0) sinon."""
        if self.centrer is None or self.trajet is None:
            return 0.0, 0.0
        vue = self._cible_vue()
        if not self._visible_en_entier(vue):
            return 0.0, 0.0
        self.centrer.voir(vue['position'], now)
        point = self.centrer.commande(drone, now)
        if point is not None and self.centrer.doit_viser(self.trajet):
            self.trajet.aller_a(*point)
        if point is None or self.centrer.state == 'PERDU':
            return 0.0, 0.0
        vx, vy, _ = self.trajet.commande(drone, now)
        return vx, vy

    def _envoyer_vitesses(self, drone, vx, vy, vz):
        if vx == 0.0 and vy == 0.0 and vz == 0.0:
            drone.hover()
        else:
            drone.send_velocity_local(vx, vy, vz)

    def _tenir(self, drone, now, vx=0.0, vy=0.0):
        """Envoie (vx, vy, vz) ; vrai si la hauteur visée est tenue depuis STABLE_DUREE."""
        vz = self.hauteur.vz(drone, now)
        if self.hauteur.state == 'ECHEC':
            self._echec(drone, 'hauteur inconnue')
            return False
        self._envoyer_vitesses(drone, vx, vy, vz)
        if self.hauteur.state != 'ATTEINTE':
            self.atteinte = None
            return False
        if self.atteinte is None:
            self.atteinte = now
        return now - self.atteinte >= STABLE_DUREE

    def run(self, drone, now):
        if self.state in ('TERMINE', 'ECHEC', 'REFUSE'):
            drone.hover()
            return

        if not drone.guided:
            if self.state is None:
                self.log.warning(f'[LARGAGE] REFUSÉ : drone {"armé" if drone.armed else "désarmé"} en '
                                 f'{drone.mode or "?"}, il doit voler en GUIDED')
                self._set_state('REFUSE')
            else:
                self._echec(drone, f'drone {"armé" if drone.armed else "désarmé"} en {drone.mode or "?"} '
                                   'pendant la mission')
            return

        if self.state is None:
            if self.centrer is not None and self.trajet is not None:
                self.log.info('[LARGAGE] centrage initial sur la cible')
                self._set_state('CENTRAGE_INIT')
            else:
                self.log.info(f'[LARGAGE] demandé à {self.hauteur_largage:.2f} m')
                self._aller_a(self.hauteur_largage, 'DESCENTE', now)

        if self.state == 'CENTRAGE_INIT':
            vx, vy = self._vitesses_xy(drone, now)
            self._envoyer_vitesses(drone, vx, vy, 0.0)
            if self.centrer.state == 'CENTRE':
                self.log.info(f'[LARGAGE] centré : descente vers {self.hauteur_largage:.2f} m')
                self._aller_a(self.hauteur_largage, 'DESCENTE', now)

        elif self.state == 'DESCENTE':
            vx, vy = self._vitesses_xy(drone, now)
            if self._tenir(drone, now, vx=vx, vy=vy):
                self.ouvrir_crochet = True
                self.crochet_ouvert_at = now
                self._set_state('LARGAGE')
            elif self.state != 'ECHEC' and now - self.debut > DELAI_HAUTEUR:
                self._echec(drone, f'{self.hauteur_largage:.2f} m non atteints en {DELAI_HAUTEUR:.0f} s '
                                   f'(hauteur : {drone.get_hauteur()}), crochet fermé')

        elif self.state == 'LARGAGE':
            self._tenir(drone, now)
            if self.state != 'ECHEC' and now - self.crochet_ouvert_at >= DUREE_OUVERTURE:
                self._aller_a(self.hauteur_remontee, 'MONTEE', now)

        elif self.state == 'MONTEE':
            if self._tenir(drone, now):
                self.log.info(f'[LARGAGE] remonté à {self.hauteur.cible:.2f} m : terminé')
                self._set_state('TERMINE')
            elif self.state != 'ECHEC' and now - self.debut > DELAI_HAUTEUR:
                self._echec(drone, f'{self.hauteur_remontee:.2f} m non atteints en {DELAI_HAUTEUR:.0f} s '
                                   f'(hauteur : {drone.get_hauteur()})')
