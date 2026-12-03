"""Outil de réglage de la hauteur de vol, utilisé par les missions (ce n'est pas un mode)."""
import math
from collections import deque

GAIN = 0.8              # 1/s : vitesse verticale = GAIN x écart
VITESSE_MAX = 0.3       # m/s
ZONE_MORTE = 0.05       # m : pas de vitesse en dessous (cible atteinte)
ECART_REPRISE = 0.10    # m : cible atteinte, puis quittée au-delà
DELAI_PERTE = 2.0       # s de hauteur inconnue avant l'échec
POIDS_ANCIEN = 0.7      # lissage des corrections : part de l'ancienne cible
ECART_REJET = 0.5       # m : correction plus loin de la cible rejetée
REJETS_REPRISE = 5      # corrections rejetées de suite et d'accord entre elles : elles remplacent la cible


class Hauteur:
    """Calcule la vitesse verticale pour atteindre puis tenir une hauteur (m au-dessus du départ, EKF).

    La mission l'envoie avec sa vitesse horizontale : drone.send_velocity_local(vx, vy, hauteur.vz(drone, now)).
    Cible donnée par set_cible(z), ou par corriger(dz, hauteur_image) : écart vertical vu par une caméra
    (déjà redressé) et hauteur du drone quand l'image a été prise (drone.hauteur_image). Ne bloque jamais.

    États : SANS_CIBLE (vz nulle), EN_COURS, ATTEINTE, HAUTEUR_INCONNUE (vz nulle), ECHEC (hauteur inconnue
    depuis DELAI_PERTE ; vz nulle jusqu'à reset()).
    """

    def __init__(self, log, hauteur_min=0.5, hauteur_max=2.0):
        self.log = log
        self.hauteur_min = hauteur_min
        self.hauteur_max = hauteur_max
        self.oublier()

    def oublier(self):
        """Plus de cible."""
        self.cible = None
        self.fige = False
        self._correction_time = None
        self._lissage = False       # une première correction a été prise
        self._rejets = deque(maxlen=REJETS_REPRISE)
        self.reset()

    def reset(self):
        """Remise à zéro de l'état (nouvelle demande de mode) ; la cible est gardée."""
        self.state = 'SANS_CIBLE' if self.cible is None else 'EN_COURS'
        self.perte = None

    def set_cible(self, z):
        self._lissage = False
        self._rejets.clear()
        self._fixer(z)

    def corriger(self, dz, hauteur_image, now):
        """Cible = hauteur_image + dz, lissée ; vrai si la mesure est prise en compte."""
        if self.fige or hauteur_image is None or not math.isfinite(dz):
            return False
        mesure = hauteur_image + dz
        if not self._lissage:
            cible = mesure
        elif abs(mesure - self.cible) <= ECART_REJET:
            cible = POIDS_ANCIEN * self.cible + (1 - POIDS_ANCIEN) * mesure
        else:
            self._rejets.append(mesure)
            if len(self._rejets) < REJETS_REPRISE or max(self._rejets) - min(self._rejets) > ECART_REJET:
                return False
            cible = sum(self._rejets) / len(self._rejets)
            self.log.warning(f'[HAUTEUR] {REJETS_REPRISE} mesures de suite loin de la cible : nouvelle cible')
        self._rejets.clear()
        self._lissage = True
        self._correction_time = now
        self._fixer(cible)
        return True

    def age_correction(self, now):
        """Âge (s) de la dernière correction prise en compte, None s'il n'y en a pas eu."""
        return None if self._correction_time is None else now - self._correction_time

    def figer(self, fige=True):
        """Corrections ignorées (près de la fenêtre) ; la cible ne bouge plus."""
        self.fige = fige

    def _fixer(self, z):
        borne = min(max(float(z), self.hauteur_min), self.hauteur_max)
        if borne != z and borne != self.cible:
            self.log.warning(f'[HAUTEUR] cible {z:.2f} m hors bornes, ramenée à {borne:.2f} m')
        self.cible = borne
        if self.state in ('SANS_CIBLE', 'ATTEINTE'):   # ATTEINTE : jugé de nouveau au prochain vz
            self.state = 'EN_COURS'

    def vz(self, drone, now):
        """Vitesse verticale à envoyer (m/s, positive vers le haut). À appeler à chaque tick."""
        if self.state == 'ECHEC':
            return 0.0
        z = drone.get_hauteur()
        if z is None:
            if self.perte is None:
                self.perte = now
                self.log.warning('[HAUTEUR] hauteur inconnue : ni montée ni descente')
            self.state = 'HAUTEUR_INCONNUE'
            if now - self.perte > DELAI_PERTE:
                self.state = 'ECHEC'
                self.log.error(f'[HAUTEUR] ÉCHEC : hauteur inconnue depuis {DELAI_PERTE:.0f} s')
            return 0.0
        self.perte = None
        if self.cible is None:
            self.state = 'SANS_CIBLE'
            return 0.0
        ecart = self.cible - z
        if abs(ecart) < ZONE_MORTE:
            self.state = 'ATTEINTE'
            return 0.0
        if self.state != 'ATTEINTE' or abs(ecart) > ECART_REPRISE:
            self.state = 'EN_COURS'
        return max(-VITESSE_MAX, min(VITESSE_MAX, GAIN * ecart))
