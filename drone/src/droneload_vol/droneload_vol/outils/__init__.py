"""Outils des missions : ils calculent, ils ne pilotent pas le drone eux-mêmes (pas des modes de main_node).

Trajet (déplacement horizontal : point, décalage, vitesse ; orientation vers la route), Hauteur (hauteur
de vol), Obstacles (limiteur et détours, branché dans Trajet), Centrer (se placer sur une cible vue par la
caméra sol ou avant). La mission calcule avec les outils et envoie une seule consigne par tick.
"""
from .centrer import Centrer
from .hauteur import Hauteur
from .obstacles import Obstacles
from .trajet import Trajet

__all__ = ['Centrer', 'Hauteur', 'Obstacles', 'Trajet']
