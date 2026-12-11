"""Outil d'évitement des obstacles, utilisé par Trajet (ce n'est pas un mode) : couches 1 et 3.

Entrée : un balayage horizontal dans le repère du drone (angle 0 = avant, positif vers la gauche ; distances
en m), reçu par main_node sur /obstacles/scan (sensor_msgs/LaserScan). Aucun capteur ne le publie encore :
le futur nœud de la caméra de profondeur avant le produira (ex. depthimage_to_laserscan).

- Couche 1, limiteur : limiter(vx, vy, cap, now) plafonne la vitesse vers l'obstacle le plus proche dans le
  couloir de la direction de marche ; nulle à moins de D_SECU. Sans balayage récent : AVEUGLE, vitesse
  plafonnée à VITESSE_AVEUGLE.
- Couche 3, contournement : bloque(now) vrai après DELAI_BLOCAGE de vitesse demandée mais refusée ;
  detour(...) propose alors un point décalé sur le côté juste assez pour dégager la route (d'après les points
  vus), en gardant le côté des détours précédents. Les obstacles vus
  sont ajoutés à la carte (type obstacle, une case de CASE m par point) pour préparer le retour.
- La couche 2 (regarder où on va) est dans Trajet (orienter).

Inactif (actif=False, paramètre obstacles de main_node, faux par défaut) : aucune limite. Ne bloque jamais.
"""
import math

D_SECU = 0.8             # m entre le capteur et l'obstacle : vitesse nulle en dessous
GAIN_FREIN = 0.8         # 1/s : vitesse vers l'obstacle = GAIN_FREIN x (distance - D_SECU)
DEMI_COULOIR = 0.6       # m : rayon du drone hélices comprises (~0,35) + marge (position, mesure)
AGE_MAX = 0.3            # s : balayage plus vieux = aveugle
VITESSE_AVEUGLE = 0.2    # m/s sans balayage récent
VITESSE_BLOCAGE = 0.05   # m/s : en dessous, la vitesse demandée est jugée refusée
DELAI_BLOCAGE = 2.0      # s de blocage avant de proposer un détour
MARGE_DETOUR = 0.2       # m ajoutés au décalage juste suffisant
DECALAGE_MAX = 2.5       # m : au-delà, pas de détour de ce côté
CASE = 0.5               # m : taille des cases des obstacles enregistrés sur la carte
PORTEE_CARTE = 3.0       # m : obstacles plus loin non enregistrés (mesure imprécise)
PERIODE_CARTE = 1.0      # s entre deux enregistrements


class Obstacles:
    def __init__(self, log, actif=False, carte=None):
        self.log = log
        self.actif = actif
        self.carte = carte
        self.points = []            # (x avant, y gauche) en m, repère du drone
        self.scan_time = None
        self.carte_time = None
        self.reset()

    def reset(self):
        """Remise à zéro de l'état (nouvelle demande de mode) ; le dernier balayage est gardé."""
        self.state = 'LIBRE' if self.actif else 'INACTIF'
        self.blocage = None         # heure du début du blocage

    def mettre_a_jour(self, angles, distances, now):
        """Nouveau balayage : angles (rad) et distances (m) ; distances non finies ou nulles ignorées."""
        self.points = [(d * math.cos(a), d * math.sin(a))
                       for a, d in zip(angles, distances) if math.isfinite(d) and d > 0]
        self.scan_time = now

    def aveugle(self, now):
        return self.scan_time is None or now - self.scan_time > AGE_MAX

    def distance_libre(self, direction, now):
        """Distance (m) jusqu'au premier obstacle dans le couloir de la direction (rad, repère du drone) ;
        math.inf si rien, None sans balayage récent."""
        if self.aveugle(now):
            return None
        c, s = math.cos(direction), math.sin(direction)
        libre = math.inf
        for x, y in self.points:
            avant = x * c + y * s
            if avant > 0 and abs(-x * s + y * c) < DEMI_COULOIR:
                libre = min(libre, avant)
        return libre

    def limiter(self, vx, vy, cap, now):
        """Vitesse (repère de la carte) plafonnée devant un obstacle ; cap du drone en rad (ENU)."""
        if not self.actif:
            return vx, vy
        v = math.hypot(vx, vy)
        if v < 1e-6:
            self.blocage = None
            return vx, vy
        direction = math.atan2(vy, vx) - cap
        libre = self.distance_libre(direction, now)
        if libre is None:
            permis = VITESSE_AVEUGLE
            self._set_state('AVEUGLE')
        else:
            permis = max(0.0, GAIN_FREIN * (libre - D_SECU))
            self._set_state('LIBRE' if permis >= v else 'FREINAGE' if permis > 0 else 'ARRET')
        if v > VITESSE_BLOCAGE and permis < VITESSE_BLOCAGE and libre is not None:
            if self.blocage is None:
                self.blocage = now
        else:
            self.blocage = None
        if permis >= v:
            return vx, vy
        return vx * permis / v, vy * permis / v

    def bloque(self, now):
        return self.actif and self.blocage is not None and now - self.blocage > DELAI_BLOCAGE

    def decalage(self, cap, direction, cote, horizon, now):
        """Plus petit décalage latéral (m, > 0) du côté cote (1 : gauche, -1 : droite) qui dégage le couloir de
        la direction de marche (rad, repère de la carte) sur horizon m ; None si plus de DECALAGE_MAX, si le
        chemin latéral est occupé, ou sans balayage récent."""
        if self.aveugle(now):
            return None
        c, s = math.cos(direction - cap), math.sin(direction - cap)
        devant = []                       # (avant, latéral vers le côté choisi) dans le repère de la route
        for x, y in self.points:
            avant, lat = x * c + y * s, cote * (-x * s + y * c)
            if 0 < avant < horizon:
                devant.append(lat)
        candidats = sorted({0.0} | {lat + DEMI_COULOIR + MARGE_DETOUR for lat in devant if lat + DEMI_COULOIR > 0})
        for d in candidats:
            if d > DECALAGE_MAX:
                return None
            if all(abs(lat - d) >= DEMI_COULOIR + MARGE_DETOUR - 1e-9 for lat in devant):
                libre = self.distance_libre(direction + cote * math.pi / 2 - cap, now)
                return d if d == 0.0 or libre >= d + DEMI_COULOIR else None
        return None

    def detour(self, position, cap, direction, horizon, now, cote_prefere=None):
        """(point, cote) : point (x, y) de la carte décalé sur le côté de la direction de marche juste assez pour
        dégager la route, du côté demandé (cote_prefere : celui des détours précédents, évite les allers-retours)
        ou du côté au plus petit décalage ; None si aucun côté ne convient."""
        self.blocage = None
        meilleur = None
        for cote in ((cote_prefere,) if cote_prefere else (1, -1)):
            d = self.decalage(cap, direction, cote, horizon, now)
            if d is not None and d > 0 and (meilleur is None or d < meilleur[0]):
                meilleur = (d, cote)
        if meilleur is None:
            self.log.warning('[OBSTACLES] aucun détour possible' + (' de ce côté' if cote_prefere else ''))
            return None
        d, cote = meilleur
        self.log.info(f'[OBSTACLES] détour de {d:.1f} m par la {"gauche" if cote > 0 else "droite"}')
        lateral = direction + cote * math.pi / 2
        return (position[0] + d * math.cos(lateral), position[1] + d * math.sin(lateral)), cote

    def enregistrer(self, position, cap, now):
        """Ajoute à la carte les obstacles vus (une vue par case de CASE m), au plus une fois par PERIODE_CARTE."""
        if (not self.actif or self.carte is None or self.aveugle(now)
                or (self.carte_time is not None and now - self.carte_time < PERIODE_CARTE)):
            return
        self.carte_time = now
        c, s = math.cos(cap), math.sin(cap)
        cases = {}
        for x, y in self.points:
            if math.hypot(x, y) > PORTEE_CARTE:
                continue
            mx, my = position[0] + x * c - y * s, position[1] + x * s + y * c
            cases.setdefault((round(mx / CASE), round(my / CASE)), []).append((mx, my))
        for (i, j), pts in cases.items():
            mx = sum(p[0] for p in pts) / len(pts)
            my = sum(p[1] for p in pts) / len(pts)
            self.carte.ajouter('obstacle', f'{i}_{j}', (mx, my, 0.0))

    def _set_state(self, state):
        if state != self.state:
            if state in ('AVEUGLE', 'ARRET'):
                self.log.warning(f'[OBSTACLES] {state}')
            self.state = state
