from .deplacement import Deplacement

# Précaution, non mesurée sur le vrai drone : juste après le décollage, l'EKF peut encore se recaler (flux
# optique peu fiable près du sol, UWB qui le corrige en quelques secondes) ; des vues prises là décaleraient la carte
DELAI_STABILISATION = 3.0   # s sans rien enregistrer après l'entrée dans le mode


class Releve:
    """Relevé du terrain : enregistre sur la carte tout ce que voit la caméra sol (carte.enregistrer_vus :
    ArUco, fenêtre, robot, images YOLO), en stationnaire, ou en allant à un point envoyé (set_point)
    pendant le relevé. Sert aux tests de la carte et de modèle aux missions qui enregistrent des points.

    besoin_position : sans position fiable, rien n'est enregistré (la carte serait fausse) et main_node
    met la mission en pause. Le point est oublié à chaque entrée dans le mode : un ancien point visé
    (mission deplacement) n'est jamais rejoint par surprise. Ne bloque jamais.

    Stabilisation : rien n'est enregistré pendant DELAI_STABILISATION après l'entrée dans le mode (voir plus haut).

    Vitesse : vitesse_max plafonnée à vitesse_detection (0,5 m/s, réglage de main_node commun aux missions
    qui détectent en avançant) : à 1 m/s et 1 m de haut, un ArUco n'est vu que 2 à 5 fois par passage,
    souvent moins que vues_min, et n'est pas placé.
    """
    besoin_position = True

    def __init__(self, log, carte, vitesse_max=0.5, precision=0.1, vitesse_detection=0.5,
                 hauteur=None):
        self.log = log
        self.carte = carte
        self.vitesse_detection = vitesse_detection
        self.deplacement = Deplacement(log, min(vitesse_max, vitesse_detection), precision, hauteur)
        self.reset()

    def reset(self):
        # États : STATIONNAIRE, ou ceux de Deplacement (EN_ROUTE, ARRIVE, ECHEC) une fois un point envoyé
        self.deplacement.point = None
        self.deplacement.hauteur.oublier()
        self.deplacement.reset()
        self.state = 'STATIONNAIRE'
        self.debut = None          # heure du premier tick dans le mode
        self.enregistre = False    # enregistrement commencé (pour ne le journaliser qu'une fois)

    def set_vitesse_max(self, vitesse_max):
        self.deplacement.vitesse_max = min(vitesse_max, self.vitesse_detection)

    def set_point(self, x, y, z=None):
        self.deplacement.set_point(x, y, z)
        self.deplacement.reset()

    def run(self, drone, now):
        if self.debut is None:
            self.debut = now
        stable = now - self.debut >= DELAI_STABILISATION
        if stable and not self.enregistre:
            self.enregistre = True
            self.log.info(f'[RELEVÉ] {DELAI_STABILISATION:.0f} s depuis l\'entrée dans le mode : enregistrement')
        if stable:
            self.carte.enregistrer_vus()
        if self.deplacement.point is None:
            drone.hover()
            self.state = 'STATIONNAIRE'
            return
        self.deplacement.run(drone, now)
        self.state = self.deplacement.state
