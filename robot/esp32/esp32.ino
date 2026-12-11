// ESP32 posé sur le robot sol PULL-E (règlement 2027, annexe 5) : relie l'UART du robot au drone par MQTT (wifi).
//
// Même fichier pour la vraie carte (Arduino IDE ou arduino-cli, carte « ESP32 Dev Module », bibliothèque
// PubSubClient) et pour la simu, où robot/simu/ le compile sur Linux (service esp32 de sim/compose.yml).
// Réglages : config.h.
//
// SQUELETTE : se connecte au wifi et au broker, envoie le heartbeat robot/ping (le drone affiche
// « ESP32 (robot sol) CONNECTÉ ») et affiche ce que dit le robot. Le relais MQTT <-> UART est à écrire
// (voir les « A FAIRE »), en même temps que mqtt_server côté drone, quand les topics seront choisis.
//
// Protocole du robot : on envoie 'D' (droite), 'G' (gauche), 'A' (arrêt) ; à l'arrêt, il répond toutes
// les 100 ms 'N' (pas aligné), 'F' (premier alignement), 'S' (second), puis le chiffre de la zone.
#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>

#include "config.h"

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

unsigned long dernierPing = 0;
unsigned long dernierEssaiMqtt = 0;
int dernierOctet = -1;   // dernier octet reçu du robot (pour n'afficher que les changements)

// Envoie 'D', 'G' ou 'A' au robot.
void envoyerRobot(char commande) {
  Serial2.write(commande);
}

// Message MQTT reçu (appelée depuis mqtt.loop()).
void onMessage(char* topic, byte* payload, unsigned int longueur) {
  Serial.printf("MQTT %s : %.*s\n", topic, (int)longueur, (const char*)payload);
  // A FAIRE : commande du drone -> robot, ex.
  //   if (strcmp(topic, "robot/cmd") == 0 && longueur == 1) envoyerRobot((char)payload[0]);
}

void connecterMqtt() {
  dernierEssaiMqtt = millis();
  if (mqtt.connect(CLIENT_ID)) {
    Serial.println("Connecté au broker MQTT");
    // A FAIRE : s'abonner aux commandes du drone, ex. mqtt.subscribe("robot/cmd");
  } else {
    Serial.printf("Broker MQTT indisponible (état %d), nouvel essai dans %d ms\n", mqtt.state(),
                  PERIODE_RECONNEXION);
  }
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUDS, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial.printf("ESP32 robot sol : broker %s:%d\n", BROKER, BROKER_PORT);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_MOT_DE_PASSE);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.println("Connexion au wifi...");
  }
  Serial.println("Wifi connecté");

  mqtt.setServer(BROKER, BROKER_PORT);
  mqtt.setCallback(onMessage);
  connecterMqtt();
}

// Appelée en boucle : ne jamais bloquer (pas de delay long).
void loop() {
  unsigned long maintenant = millis();

  // MQTT : traite les messages reçus, reconnecte si besoin
  if (!mqtt.connected() && maintenant - dernierEssaiMqtt >= PERIODE_RECONNEXION) {
    connecterMqtt();
  }
  mqtt.loop();

  // Heartbeat vers le drone
  if (mqtt.connected() && maintenant - dernierPing >= PERIODE_PING) {
    dernierPing = maintenant;
    mqtt.publish("robot/ping", "1");
  }

  // Octets envoyés par le robot
  while (Serial2.available() > 0) {
    int octet = Serial2.read();
    if (octet != dernierOctet) {
      Serial.printf("robot -> '%c'\n", (char)octet);
      dernierOctet = octet;
    }
    // A FAIRE : relayer l'état du robot au drone, ex.
    //   char message[2] = {(char)octet, 0};
    //   mqtt.publish("robot/etat", message);
  }
}
