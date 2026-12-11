// Imitation du wifi de l'ESP32 pour la simu : toujours connecté (le conteneur est déjà sur le réseau).
#pragma once

#include "Arduino.h"

#define WIFI_STA 1
#define WL_CONNECTED 3

class WiFiClass {
 public:
  void mode(int) {}
  void begin(const char*, const char*) {}
  int status() { return WL_CONNECTED; }
};

extern WiFiClass WiFi;

// Client TCP : en simu, PubSubClient ouvre lui-même sa socket, cette classe ne sert qu'à garder la même
// écriture que sur l'ESP32 (PubSubClient mqtt(wifiClient)).
class WiFiClient {};
