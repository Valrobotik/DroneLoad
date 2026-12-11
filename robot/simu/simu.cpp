// Couche de simulation de l'ESP32 : implémente Arduino.h, WiFi.h et PubSubClient.h sur Linux, et le main()
// qui appelle setup() puis loop() comme le fait l'ESP32. Compilée avec le sketch par robot/simu/lancer.sh.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <thread>

#include "Arduino.h"
#include "PubSubClient.h"
#include "WiFi.h"

void setup();
void loop();

// --- Temps ------------------------------------------------------------------------------------------------

static const auto DEMARRAGE = std::chrono::steady_clock::now();

unsigned long millis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - DEMARRAGE)
      .count();
}

void delay(unsigned long ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// Connexion TCP non bloquante au-delà de timeout_ms ; descripteur ou -1.
static int connecterTcp(const char* hote, uint16_t port, int timeout_ms) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return -1;
  sockaddr_in adresse{};
  adresse.sin_family = AF_INET;
  adresse.sin_port = htons(port);
  if (inet_pton(AF_INET, hote, &adresse.sin_addr) != 1) {
    close(fd);
    return -1;
  }
  fcntl(fd, F_SETFL, O_NONBLOCK);
  if (connect(fd, reinterpret_cast<sockaddr*>(&adresse), sizeof(adresse)) < 0 && errno != EINPROGRESS) {
    close(fd);
    return -1;
  }
  pollfd p{fd, POLLOUT, 0};
  int erreur = 0;
  socklen_t taille = sizeof(erreur);
  if (poll(&p, 1, timeout_ms) != 1 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &erreur, &taille) < 0 || erreur) {
    close(fd);
    return -1;
  }
  int un = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &un, sizeof(un));
  return fd;
}

// --- Serial et Serial2 ------------------------------------------------------------------------------------

HardwareSerial Serial(0);
HardwareSerial Serial2(2);
WiFiClass WiFi;

static const char* ROBOT_HOTE = "127.0.0.1";
static uint16_t robotPort() {
  const char* port = getenv("ESP32_UART_PORT");   // port TCP du robot simulé, 5610 par défaut
  return port ? static_cast<uint16_t>(atoi(port)) : 5610;
}

void HardwareSerial::begin(unsigned long, uint32_t, int, int) {
  if (numero_ == 2) relier();
}

bool HardwareSerial::relier() {
  if (fd_ >= 0) return true;
  if (essaye_ && millis() - dernierEssai_ < 2000) return false;
  essaye_ = true;
  dernierEssai_ = millis();
  fd_ = connecterTcp(ROBOT_HOTE, robotPort(), 500);
  if (fd_ >= 0) {
    std::printf("[simu] Serial2 reliée au robot simulé (TCP %u)\n", robotPort());
  } else {
    std::printf("[simu] robot simulé injoignable (TCP %u), nouvel essai dans 2 s\n", robotPort());
  }
  std::fflush(stdout);
  return fd_ >= 0;
}

int HardwareSerial::available() {
  if (numero_ != 2 || !relier()) return 0;
  if (debut_ == fin_) {
    debut_ = fin_ = 0;
    ssize_t n = recv(fd_, tampon_, sizeof(tampon_), MSG_DONTWAIT);
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
      std::printf("[simu] liaison avec le robot simulé perdue (refusée s'il a déjà un client)\n");
      std::fflush(stdout);
      close(fd_);
      fd_ = -1;
      return 0;
    }
    if (n > 0) fin_ = static_cast<int>(n);
  }
  return fin_ - debut_;
}

int HardwareSerial::read() {
  if (available() <= 0) return -1;
  return tampon_[debut_++];
}

size_t HardwareSerial::write(uint8_t octet) {
  if (numero_ != 2) {
    std::putchar(octet);
    return 1;
  }
  if (!relier()) return 0;
  return send(fd_, &octet, 1, MSG_NOSIGNAL) == 1 ? 1 : 0;
}

size_t HardwareSerial::print(const char* texte) {
  size_t n = std::fputs(texte, stdout) >= 0 ? std::strlen(texte) : 0;
  std::fflush(stdout);
  return n;
}

size_t HardwareSerial::println(const char* texte) {
  size_t n = print(texte);
  return n + print("\n");
}

size_t HardwareSerial::printf(const char* format, ...) {
  va_list args;
  va_start(args, format);
  int n = std::vprintf(format, args);
  va_end(args);
  std::fflush(stdout);
  return n > 0 ? n : 0;
}

// --- PubSubClient (MQTT 3.1.1, QoS 0) ----------------------------------------------------------------------

static const uint16_t KEEPALIVE = 15;   // s, comme MQTT_KEEPALIVE de PubSubClient

static void ajouterChaine(uint8_t* p, size_t& n, const char* s) {
  size_t l = std::strlen(s);
  p[n++] = static_cast<uint8_t>(l >> 8);
  p[n++] = static_cast<uint8_t>(l & 0xff);
  std::memcpy(p + n, s, l);
  n += l;
}

// Paquet = en-tête fixe (type, longueur restante codée sur 1 à 4 octets) + corps.
static size_t paquet(uint8_t* sortie, uint8_t type, const uint8_t* corps, size_t longueur) {
  size_t n = 0;
  sortie[n++] = type;
  size_t reste = longueur;
  do {
    uint8_t o = reste % 128;
    reste /= 128;
    if (reste) o |= 0x80;
    sortie[n++] = o;
  } while (reste);
  std::memcpy(sortie + n, corps, longueur);
  return n + longueur;
}

PubSubClient& PubSubClient::setServer(const char* hote, uint16_t port) {
  hote_ = hote;
  port_ = port;
  return *this;
}

PubSubClient& PubSubClient::setCallback(void (*callback)(char*, uint8_t*, unsigned int)) {
  callback_ = callback;
  return *this;
}

bool PubSubClient::envoyer(const uint8_t* donnees, size_t longueur) {
  if (fd_ < 0) return false;
  if (send(fd_, donnees, longueur, MSG_NOSIGNAL) != static_cast<ssize_t>(longueur)) {
    perdre();
    return false;
  }
  dernierEnvoi_ = millis();
  return true;
}

void PubSubClient::perdre() {
  if (fd_ >= 0) close(fd_);
  fd_ = -1;
  rempli_ = 0;
  etat_ = MQTT_CONNECTION_LOST;
}

bool PubSubClient::connect(const char* id) {
  if (fd_ >= 0) close(fd_);
  rempli_ = 0;
  fd_ = connecterTcp(hote_, port_, 1000);
  if (fd_ < 0) {
    etat_ = MQTT_CONNECT_FAILED;
    return false;
  }
  uint8_t corps[300], sortie[310];
  size_t n = 0;
  ajouterChaine(corps, n, "MQTT");
  corps[n++] = 4;      // MQTT 3.1.1
  corps[n++] = 0x02;   // session propre
  corps[n++] = KEEPALIVE >> 8;
  corps[n++] = KEEPALIVE & 0xff;
  ajouterChaine(corps, n, id);
  if (!envoyer(sortie, paquet(sortie, 0x10, corps, n))) {
    etat_ = MQTT_CONNECT_FAILED;
    return false;
  }
  // CONNACK attendu (bloquant, comme PubSubClient) : 20 02 00 <code>
  uint8_t reponse[4];
  size_t recu = 0;
  unsigned long debut = millis();
  while (recu < 4 && millis() - debut < 2000) {
    pollfd p{fd_, POLLIN, 0};
    if (poll(&p, 1, 100) == 1) {
      ssize_t r = recv(fd_, reponse + recu, 4 - recu, 0);
      if (r <= 0) break;
      recu += r;
    }
  }
  if (recu < 4 || reponse[0] != 0x20 || reponse[3] != 0) {
    close(fd_);
    fd_ = -1;
    etat_ = recu < 4 ? MQTT_CONNECTION_TIMEOUT : reponse[3];
    return false;
  }
  etat_ = MQTT_CONNECTED;
  return true;
}

bool PubSubClient::connected() { return fd_ >= 0 && etat_ == MQTT_CONNECTED; }

bool PubSubClient::publish(const char* topic, const char* payload) {
  if (!connected()) return false;
  uint8_t corps[1024], sortie[1030];
  size_t n = 0;
  ajouterChaine(corps, n, topic);
  size_t l = std::strlen(payload);
  if (n + l > sizeof(corps)) return false;
  std::memcpy(corps + n, payload, l);
  return envoyer(sortie, paquet(sortie, 0x30, corps, n + l));
}

bool PubSubClient::subscribe(const char* topic) {
  if (!connected()) return false;
  uint8_t corps[300], sortie[310];
  size_t n = 0;
  corps[n++] = idPaquet_ >> 8;
  corps[n++] = idPaquet_ & 0xff;
  idPaquet_ = idPaquet_ == 0xffff ? 1 : idPaquet_ + 1;
  ajouterChaine(corps, n, topic);
  corps[n++] = 0;   // QoS 0
  return envoyer(sortie, paquet(sortie, 0x82, corps, n));
}

void PubSubClient::traiter(uint8_t type, const uint8_t* corps, size_t longueur) {
  if ((type & 0xf0) != 0x30 || longueur < 2 || callback_ == nullptr) return;   // PUBLISH seulement
  size_t lt = (corps[0] << 8) | corps[1];
  if (2 + lt > longueur) return;
  size_t debut = 2 + lt + ((type & 0x06) ? 2 : 0);   // identifiant de paquet si QoS > 0
  if (debut > longueur) return;
  char topic[256];
  size_t l = lt < sizeof(topic) - 1 ? lt : sizeof(topic) - 1;
  std::memcpy(topic, corps + 2, l);
  topic[l] = 0;
  callback_(topic, const_cast<uint8_t*>(corps + debut), static_cast<unsigned int>(longueur - debut));
}

bool PubSubClient::loop() {
  if (!connected()) return false;
  ssize_t r = recv(fd_, tampon_ + rempli_, sizeof(tampon_) - rempli_, MSG_DONTWAIT);
  if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
    perdre();
    return false;
  }
  if (r > 0) rempli_ += r;
  // Découpe les paquets complets du tampon
  while (rempli_ >= 2) {
    size_t longueur = 0, i = 1, facteur = 1;
    bool complet = false;
    while (i < rempli_ && i <= 4) {
      longueur += (tampon_[i] & 0x7f) * facteur;
      facteur *= 128;
      if (!(tampon_[i++] & 0x80)) {
        complet = true;
        break;
      }
    }
    if (!complet || rempli_ < i + longueur) break;
    traiter(tampon_[0], tampon_ + i, longueur);
    std::memmove(tampon_, tampon_ + i + longueur, rempli_ - i - longueur);
    rempli_ -= i + longueur;
  }
  if (rempli_ == sizeof(tampon_)) rempli_ = 0;   // paquet trop gros : jeté
  // Keepalive : PINGREQ si rien envoyé depuis la moitié du délai
  if (millis() - dernierEnvoi_ > KEEPALIVE * 500UL) {
    const uint8_t ping[2] = {0xc0, 0x00};
    envoyer(ping, 2);
  }
  return connected();
}

// --- main : ce que fait le cœur Arduino de l'ESP32 --------------------------------------------------------

int main() {
  setup();
  for (;;) {
    loop();
    delay(1);   // l'ESP32 boucle sans pause ; ici pour ne pas occuper un cœur à 100 %
  }
}
