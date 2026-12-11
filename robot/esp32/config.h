// Réglages de l'ESP32 du robot sol. Seul fichier qui change entre la simu et la vraie carte.
#pragma once

#ifdef SIMU
// Simulation (robot/simu/) : tous les conteneurs partagent le réseau de gz-server, le broker est en local.
// Le wifi et les broches sont ignorés : Serial2 est relié au robot simulé (sim/scripts/robot_sim.py).
#define BROKER "127.0.0.1"
#else
// Vraie carte : le mosquitto de la Pi (listener 1883 sur toutes ses interfaces, rôle pi d'install/).
#define BROKER "192.168.1.10"   // A REMPLIR : IP fixe de la Pi sur le wifi
#endif

#define BROKER_PORT 1883
#define WIFI_SSID "A_REMPLIR"
#define WIFI_MOT_DE_PASSE "A_REMPLIR"   // ne pas committer le vrai mot de passe
#define CLIENT_ID "esp32-robot"

// UART du robot PULL-E : 57600 8N1, sans contrôle de flux (annexe 5 du règlement).
// L'ESP32 est en 3,3 V : convertisseur de niveau sur RX si l'UART du robot est en 5 V (robot/README.md).
#define UART_BAUDS 57600
#define PIN_RX 16   // RX de l'ESP32 <- TX du robot
#define PIN_TX 17   // TX de l'ESP32 -> RX du robot

#define PERIODE_PING 1000          // ms ; le drone déclare l'ESP32 déconnecté après 4 s sans robot/ping
#define PERIODE_RECONNEXION 2000   // ms entre deux essais de connexion au broker
