from ..outils.centrer import Centrer
from ..outils.hauteur import Hauteur
from ..outils.trajet import Trajet


class CentrerAruco:
    """Mode centrer_aruco : place le crochet à la verticale d'un ArUco vu par la caméra sol, puis le tient.

    ArUco = classe demandée (/mission/target_class, commande MQTT set_class, ex. « 0 » pour la zone A).
    Mode de test de l'outil Centrer, piloté par MQTT (set_class puis set_mode, pas de touche du dashboard) ;
    les missions de dépôt utiliseront l'outil directement. Hauteur gardée (celle de l'entrée dans le mode) ;
    hauteur inconnue : stationnaire, comme Deplacement.

    États : SANS_CLASSE (pas d'identifiant d'ArUco), puis ceux de Centrer (SANS_CIBLE : jamais vu,
    APPROCHE, CENTRE, PERDU), ECHEC (Trajet ou hauteur en échec). Sans cible : stationnaire.
    besoin_position : main_node la met en pause sans position fiable. Ne bloque jamais.
    """
    besoin_position = True

    def __init__(self, log, carte, crochet=(0.0, 0.0), vitesse_max=0.5, hauteur=None, obstacles=None):
        self.log = log
        self.carte = carte
        self.centrer = Centrer(log, 'sol', crochet)
        self.trajet = Trajet(log, vitesse_max, precision=0.03, obstacles=obstacles)
        self.hauteur = hauteur or Hauteur(log)
        self.aruco = None
        self.reset()

    def set_classe(self, classe):
        """Identifiant de l'ArUco visé (texte) ; faux s'il n'est pas numérique."""
        try:
            aruco = int(classe)
        except (TypeError, ValueError):
            return False
        if aruco != self.aruco:
            self.aruco = aruco
            self.centrer.oublier()
            self.trajet.oublier()
        return True

    def reset(self):
        self.centrer.oublier()   # la cible est revue à chaque entrée dans le mode
        self.trajet.oublier()
        self.hauteur.oublier()
        self.image = None         # dernière image ArUco prise en compte
        self.state = 'SANS_CLASSE' if self.aruco is None else 'SANS_CIBLE'

    def run(self, drone, now):
        if self.aruco is None:
            self.state = 'SANS_CLASSE'
            drone.hover()
            return
        if self.state == 'ECHEC':
            drone.hover()
            return
        if self.hauteur.cible is None:
            z = drone.get_hauteur()
            if z is not None:
                self.hauteur.set_cible(z)
        if self.image != self.carte.image_aruco:   # une mesure par image analysée
            self.image = self.carte.image_aruco
            for a in self.carte.arucos_vus():
                if a['id'] == self.aruco:
                    self.centrer.voir(a['position'], now)
        point = self.centrer.commande(drone, now)
        self.state = self.centrer.state
        if point is None:
            drone.hover()
            return
        if self.centrer.doit_viser(self.trajet):
            self.trajet.aller_a(*point)
        vz = self.hauteur.vz(drone, now)
        if self.hauteur.state == 'HAUTEUR_INCONNUE':
            # Stationnaire (tenu par la Pixhawk) ; une perte courte ne fait pas échouer la mission
            drone.hover()
            return
        vx, vy, yaw_rate = self.trajet.commande(drone, now)
        if self.trajet.state == 'ECHEC' or self.hauteur.state == 'ECHEC':
            self.log.error('[CENTRER_ARUCO] ÉCHEC (trajet ou hauteur)')
            self.state = 'ECHEC'
            drone.hover()
            return
        if vx == 0.0 and vy == 0.0 and vz == 0.0 and not yaw_rate:
            drone.hover()
        elif yaw_rate is None:
            drone.send_velocity_local(vx, vy, vz)
        else:
            drone.send_velocity_local(vx, vy, vz, yaw_rate)
