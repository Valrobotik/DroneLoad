// Imitation minimale de l'API Arduino ESP32, pour compiler robot/esp32/esp32.ino sur Linux dans la simu
// (jamais utilisée sur la vraie carte).
// Ne couvre que ce qu'utilise le sketch : ajouter ici ce qui manque s'il en utilise davantage.
//   Serial  : la console (sortie standard du conteneur, docker compose logs esp32) ;
//   Serial2 : l'UART du robot, en simu le port TCP du robot simulé (sim/scripts/robot_sim.py) ;
//   millis(), delay().
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>

typedef uint8_t byte;

#define SERIAL_8N1 0x800001c

unsigned long millis();
void delay(unsigned long ms);

class HardwareSerial {
 public:
  explicit HardwareSerial(int numero) : numero_(numero) {}
  // Serial : console. Serial2 : se connecte au robot simulé (broches ignorées). La liaison se refait seule
  // si le robot simulé redémarre : une vraie UART ne se « déconnecte » pas, le sketch n'a rien à gérer.
  void begin(unsigned long bauds, uint32_t config = SERIAL_8N1, int rx = -1, int tx = -1);
  int available();
  int read();
  size_t write(uint8_t octet);
  size_t print(const char* texte);
  size_t println(const char* texte = "");
  size_t printf(const char* format, ...) __attribute__((format(printf, 2, 3)));

 private:
  bool relier();
  int numero_;
  int fd_ = -1;
  unsigned long dernierEssai_ = 0;
  bool essaye_ = false;
  uint8_t tampon_[256];
  int debut_ = 0, fin_ = 0;
};

extern HardwareSerial Serial;
extern HardwareSerial Serial2;
