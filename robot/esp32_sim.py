"""ESP32 simulé, posé sur le robot PULL-E : relié au robot par son UART, et au drone par MQTT (wifi).

SQUELETTE : il ouvre l'UART et le broker, envoie le heartbeat robot/ping (le drone affiche déjà
« ESP32 (robot sol) CONNECTÉ ») et journalise ce que dit le robot. Le relais MQTT <-> UART n'est pas écrit :
voir les deux « A FAIRE », à remplir en même temps que le code du vrai ESP32 et que mqtt_server.

Il est écrit comme un programme Arduino, pour être recopié fonction par fonction en C++ :
- réglages en tête (le futur config.h) ;
- setup() une fois au démarrage, puis loop() appelée en boucle, jamais bloquante (pas de sleep long) ;
- on_message() appelée par la bibliothèque MQTT à chaque message reçu (PubSubClient : client.setCallback) ;
- millis() pour le temps.
Équivalences : self.uart (pyserial) = Serial2 ; self.mqtt (paho) = PubSubClient ; print = Serial.println.

Lancé par le service esp32 de sim/compose.yml. À la main, depuis sim/ :
    docker compose exec companion python3 robot/esp32_sim.py
"""
import os
import time

import paho.mqtt.client as mqtt
import serial

# --- Réglages (config.h du vrai ESP32) -------------------------------------------------------------------
# UART du robot : 57600 8N1, sans contrôle de flux (annexe 5). En simu, le port TCP de sim/scripts/robot_sim.py ;
# sur l'ESP32 : Serial2.begin(57600, SERIAL_8N1, PIN_RX, PIN_TX).
UART = os.environ.get('ESP32_UART', 'socket://127.0.0.1:5610')
UART_BAUDS = 57600
# Broker MQTT : le mosquitto de la Pi (listener 1883 sur toutes ses interfaces, rôle pi d'install/).
# En simu 127.0.0.1 (tous les conteneurs partagent le réseau de gz-server) ; sur l'ESP32, l'IP fixe de la
# Pi sur le wifi, avec WIFI_SSID et WIFI_MOT_DE_PASSE (pas de wifi à gérer ici).
BROKER = os.environ.get('ESP32_BROKER', '127.0.0.1')
BROKER_PORT = 1883
CLIENT_ID = 'esp32-robot'
PERIODE_PING = 1000          # ms ; le drone déclare l'ESP32 déconnecté après 4 s sans ping
PERIODE_RECONNEXION = 2000   # ms entre deux essais d'ouverture de l'UART ou du broker


def millis():
    return int(time.monotonic() * 1000)


class Esp32:
    def __init__(self):
        self.uart = None
        self.mqtt = None
        self.dernier_ping = 0
        self.dernier_essai_uart = -PERIODE_RECONNEXION
        self.dernier_essai_mqtt = -PERIODE_RECONNEXION
        self.dernier_octet = None   # dernier octet reçu du robot (pour ne journaliser que les changements)

    # --- setup() : une fois au démarrage ----------------------------------------------------------------
    def setup(self):
        print(f'ESP32 simulé : UART {UART} ({UART_BAUDS} 8N1), broker {BROKER}:{BROKER_PORT}', flush=True)
        self.mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=CLIENT_ID)
        self.mqtt.on_message = self.on_message
        self.ouvrir_uart()
        self.connecter_mqtt()

    def ouvrir_uart(self):
        self.dernier_essai_uart = millis()
        try:
            self.uart = serial.serial_for_url(UART, baudrate=UART_BAUDS, bytesize=8, parity='N', stopbits=1,
                                              timeout=0)
            print('UART du robot ouverte', flush=True)
        except (serial.SerialException, OSError) as e:
            self.uart = None
            print(f'UART du robot indisponible ({e}), nouvel essai dans {PERIODE_RECONNEXION} ms', flush=True)

    def connecter_mqtt(self):
        self.dernier_essai_mqtt = millis()
        try:
            self.mqtt.connect(BROKER, BROKER_PORT, keepalive=10)
            # A FAIRE : s'abonner aux commandes du drone pour le robot, ex. self.mqtt.subscribe('robot/cmd')
            print('Connecté au broker MQTT', flush=True)
        except OSError as e:
            print(f'Broker MQTT indisponible ({e}), nouvel essai dans {PERIODE_RECONNEXION} ms', flush=True)

    # --- loop() : appelée en boucle, ne bloque jamais -----------------------------------------------------
    def loop(self):
        maintenant = millis()

        # MQTT : traite les messages reçus (appelle on_message), reconnecte si besoin
        self.mqtt.loop(timeout=0)
        if not self.mqtt.is_connected() and maintenant - self.dernier_essai_mqtt >= PERIODE_RECONNEXION:
            self.connecter_mqtt()

        # Heartbeat vers le drone
        if self.mqtt.is_connected() and maintenant - self.dernier_ping >= PERIODE_PING:
            self.dernier_ping = maintenant
            self.mqtt.publish('robot/ping', '1')

        # UART : octets envoyés par le robot ('N', 'F', 'S', ou le chiffre de la zone, toutes les 100 ms à l'arrêt)
        if self.uart is None:
            if maintenant - self.dernier_essai_uart >= PERIODE_RECONNEXION:
                self.ouvrir_uart()
            return
        try:
            donnees = self.uart.read(64)
        except (serial.SerialException, OSError) as e:
            print(f'UART du robot perdue ({e})', flush=True)
            self.uart.close()
            self.uart = None
            return
        for octet in donnees:
            c = chr(octet)
            if c != self.dernier_octet:
                print(f'robot -> {c!r}', flush=True)
                self.dernier_octet = c
            # A FAIRE : relayer l'état du robot au drone, ex. self.mqtt.publish('robot/etat', c)

    # --- on_message() : message MQTT reçu (appelée depuis self.mqtt.loop) ---------------------------------
    def on_message(self, client, userdata, msg):
        print(f'MQTT {msg.topic} : {msg.payload!r}', flush=True)
        # A FAIRE : commande du drone -> octet 'D', 'G' ou 'A' sur l'UART du robot, ex.
        #   if msg.topic == 'robot/cmd' and msg.payload in (b'D', b'G', b'A') and self.uart is not None:
        #       self.uart.write(msg.payload)

    def envoyer_robot(self, commande):
        """Envoie 'D', 'G' ou 'A' au robot (sera appelée par on_message)."""
        if self.uart is not None:
            self.uart.write(commande.encode('ascii'))


def main():
    esp = Esp32()
    esp.setup()
    while True:
        esp.loop()
        time.sleep(0.005)   # l'ESP32 boucle sans pause ; ici pour ne pas occuper un cœur à 100 %


if __name__ == '__main__':
    main()
