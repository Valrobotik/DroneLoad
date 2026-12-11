// Imitation de la bibliothèque PubSubClient (MQTT 3.1.1, QoS 0) pour la simu, mêmes signatures que
// l'originale pour les fonctions utilisées par robot/esp32/esp32.ino. Sur la vraie carte, c'est la
// bibliothèque PubSubClient (Nick O'Leary) qui est utilisée.
#pragma once

#include "Arduino.h"
#include "WiFi.h"

#define MQTT_CALLBACK_SIGNATURE void (*callback)(char*, uint8_t*, unsigned int)

// Valeurs de state(), comme PubSubClient
#define MQTT_CONNECTION_TIMEOUT -4
#define MQTT_CONNECTION_LOST -3
#define MQTT_CONNECT_FAILED -2
#define MQTT_DISCONNECTED -1
#define MQTT_CONNECTED 0

class PubSubClient {
 public:
  explicit PubSubClient(WiFiClient&) {}
  PubSubClient& setServer(const char* hote, uint16_t port);
  PubSubClient& setCallback(MQTT_CALLBACK_SIGNATURE);
  bool connect(const char* id);
  bool connected();
  bool loop();
  bool publish(const char* topic, const char* payload);
  bool subscribe(const char* topic);
  int state() { return etat_; }

 private:
  bool envoyer(const uint8_t* donnees, size_t longueur);
  void perdre();
  void traiter(uint8_t type, const uint8_t* corps, size_t longueur);
  const char* hote_ = "127.0.0.1";
  uint16_t port_ = 1883;
  void (*callback_)(char*, uint8_t*, unsigned int) = nullptr;
  int fd_ = -1;
  int etat_ = MQTT_DISCONNECTED;
  uint16_t idPaquet_ = 1;
  unsigned long dernierEnvoi_ = 0;
  uint8_t tampon_[4096];
  size_t rempli_ = 0;
};
