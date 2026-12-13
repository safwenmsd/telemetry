/*
  PARTIE 2 - ESP32 #1 (PASSERELLE) : CAN -> résumé -> LoRa

  Reprend la partie 1 (lecture CAN, statistiques, alarmes locales) et ajoute
  l'envoi d'un paquet LoRa de 26 octets à la fin de chaque fenêtre.

  Matériel : ESP32 + SN65HVD230 (CAN) + Ra-02 / SX1278 433 MHz (LoRa) + antenne 17,3 cm
  Bibliothèque : "LoRa" de Sandeep Mistry
  Fichier requis dans le même dossier : paquet.h
*/

#include <SPI.h>
#include <LoRa.h>
#include "driver/twai.h"
#include "paquet.h"

// ---------------- Broches ----------------
#define CAN_TX_PIN   25
#define CAN_RX_PIN   26
#define ALARM_PIN    27

#define LORA_CS      5      // NSS
#define LORA_RST     14
#define LORA_DIO0    2      // si problème au téléversement, passer sur GPIO 4
// SPI (VSPI par défaut) : SCK = 18, MISO = 19, MOSI = 23

// ---------------- Configuration ----------------
#define NODE_ID          1          // identifiant de cette passerelle
#define CAN_ID_NODE0     0x100
#define CAN_TIMEOUT_MS   1000
#define ALARM_HOLD_MS    5000

// Fenêtre = intervalle d'émission LoRa.
// Paquet 26 octets en SF7/125 kHz = environ 62 ms d'émission.
// 10 s => 0,6 % de duty cycle. VERIFIER la limite applicable en 433 MHz dans ton pays.
#define WINDOW_MS        10000

// LoRa (doivent être identiques côté récepteur)
#define LORA_FREQ        433E6      // SX1278 = bande 433 MHz (PAS 868). Vérifier la réglementation locale
#define LORA_SF          7          // 7 = rapide, 10-12 = portée max mais bien plus lent
#define LORA_BW          125E3
#define LORA_TX_DBM      10         // 10 dBm = prudent en 433 MHz ; vérifier la limite locale
#define LORA_SYNC_WORD   0x12

// ---------------- SEUILS D'ALARME (à adapter) ----------------
const float I_MAX_A = 30.0f;
const float V_MIN_V = 9.0f;
const float V_MAX_V = 15.0f;
const float T_MAX_C = 60.0f;

#define ST_INA_FAULT   0x01
#define ST_TEMP_FAULT  0x02

#define AL_OVERCURRENT 0x01
#define AL_OVERVOLT    0x02
#define AL_UNDERVOLT   0x04
#define AL_OVERTEMP    0x08
#define AL_SENSOR      0x10
#define AL_CAN_TIMEOUT 0x20

// ---------------- Statistiques ----------------
struct Stat {
  float sum = 0, mn = 1e9f, mx = -1e9f;
  uint32_t n = 0;
  void add(float x) { sum += x; if (x < mn) mn = x; if (x > mx) mx = x; n++; }
  float avg() const { return n ? sum / n : 0; }
  float lo()  const { return n ? mn : 0; }
  float hi()  const { return n ? mx : 0; }
  void reset() { sum = 0; mn = 1e9f; mx = -1e9f; n = 0; }
};

Stat sI, sV, sT;
uint32_t framesInWindow = 0;
uint32_t lostTotal = 0;
uint8_t  lastCnt = 0;
bool     haveCnt = false;
uint8_t  nodeStatus = 0;
uint32_t lastRx = 0;
uint32_t tWindow = 0;

uint8_t  alarmFlags = 0;
uint8_t  windowAlarmFlags = 0;     // alarmes vues pendant la fenêtre (pour ne rien rater)
uint32_t alarmUntil = 0;

bool     loraOk = false;
uint8_t  loraSeq = 0;

// ---------------- CAN ----------------
bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;   // grande file : l'émission LoRa bloque la boucle ~60 ms
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

void canCheck() {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF)      twai_initiate_recovery();
  else if (s.state == TWAI_STATE_STOPPED) twai_start();
}

// ---------------- LoRa ----------------
bool loraInit() {
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQ)) return false;
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(5);
  LoRa.setTxPower(LORA_TX_DBM);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();
  return true;
}

static int16_t toI16(float x, float scale) {
  return (int16_t)lroundf(constrain(x * scale, -32768.0f, 32767.0f));
}
static uint16_t toU16(float x, float scale) {
  return (uint16_t)lroundf(constrain(x * scale, 0.0f, 65535.0f));
}

void sendLoRa() {
  if (!loraOk) return;

  Paquet p = {};
  p.magic      = PKT_MAGIC;
  p.version    = PKT_VERSION;
  p.nodeId     = NODE_ID;
  p.seq        = loraSeq++;
  p.alarmFlags = windowAlarmFlags | alarmFlags;
  p.nodeStatus = nodeStatus;
  p.lostCan    = (lostTotal > 65535) ? 65535 : (uint16_t)lostTotal;

  p.i_avg = toI16(sI.avg(), 100);  p.i_min = toI16(sI.lo(), 100);  p.i_max = toI16(sI.hi(), 100);
  p.v_avg = toU16(sV.avg(), 100);  p.v_min = toU16(sV.lo(), 100);  p.v_max = toU16(sV.hi(), 100);
  p.t_avg = toI16(sT.avg(), 10);   p.t_min = toI16(sT.lo(), 10);   p.t_max = toI16(sT.hi(), 10);

  uint32_t t0 = millis();
  LoRa.beginPacket();
  LoRa.write((const uint8_t *)&p, sizeof(p));
  LoRa.endPacket();                       // bloquant jusqu'à la fin de l'émission
  uint32_t dt = millis() - t0;

  Serial.printf("LoRa envoye : seq=%u taille=%u octets duree=%lu ms\n",
                p.seq, (unsigned)sizeof(p), (unsigned long)dt);
}

// ---------------- Alarmes ----------------
void raiseAlarm(uint8_t flags) {
  uint8_t fresh = flags & ~alarmFlags;
  alarmFlags |= flags;
  windowAlarmFlags |= flags;
  alarmUntil = millis() + ALARM_HOLD_MS;
  if (fresh) Serial.printf("!!! ALARME 0x%02X (nouveau) -> cumul 0x%02X\n", fresh, alarmFlags);
}

void checkThresholds(float i, float v, float t, uint8_t st) {
  uint8_t f = 0;
  if (fabsf(i) > I_MAX_A) f |= AL_OVERCURRENT;
  if (v > V_MAX_V)        f |= AL_OVERVOLT;
  if (v < V_MIN_V)        f |= AL_UNDERVOLT;
  if (!(st & ST_TEMP_FAULT) && t > T_MAX_C) f |= AL_OVERTEMP;
  if (st & (ST_INA_FAULT | ST_TEMP_FAULT))  f |= AL_SENSOR;
  if (f) raiseAlarm(f);
}

void updateAlarmOutput() {
  if (alarmFlags && (int32_t)(millis() - alarmUntil) >= 0) {
    alarmFlags = 0;
    Serial.println("Alarme terminee (retour a la normale)");
  }
  digitalWrite(ALARM_PIN, alarmFlags ? HIGH : LOW);
}

// ---------------- Décodage d'une trame CAN ----------------
void handleFrame(const twai_message_t &m) {
  if (m.identifier != CAN_ID_NODE0 || m.data_length_code < 8) return;

  int16_t  i_raw = (int16_t) ((m.data[0] << 8) | m.data[1]);
  uint16_t v_raw = (uint16_t)((m.data[2] << 8) | m.data[3]);
  int16_t  t_raw = (int16_t) ((m.data[4] << 8) | m.data[5]);
  uint8_t  cnt   = m.data[6];
  uint8_t  st    = m.data[7];

  float i = i_raw / 100.0f;
  float v = v_raw / 100.0f;
  float t = t_raw / 10.0f;

  if (haveCnt) {
    uint8_t expected = lastCnt + 1;
    lostTotal += (uint8_t)(cnt - expected);
  }
  lastCnt = cnt;
  haveCnt = true;

  lastRx = millis();
  nodeStatus = st;
  framesInWindow++;

  if (!(st & ST_INA_FAULT)) { sI.add(i); sV.add(v); }
  if (!(st & ST_TEMP_FAULT)) sT.add(t);

  checkThresholds(i, v, t, st);
}

// ---------------- Fin de fenêtre : affichage + envoi LoRa ----------------
void endWindow() {
  Serial.println("------------------------------------------------");
  Serial.printf("Fenetre %lu s | trames CAN: %lu | perdues (cumul): %lu | statut noeud: 0x%02X | alarmes: 0x%02X\n",
                (unsigned long)(WINDOW_MS / 1000), (unsigned long)framesInWindow,
                (unsigned long)lostTotal, nodeStatus, windowAlarmFlags | alarmFlags);
  Serial.printf("Courant     moy=%7.3f  min=%7.3f  max=%7.3f  A\n", sI.avg(), sI.lo(), sI.hi());
  Serial.printf("Tension     moy=%7.2f  min=%7.2f  max=%7.2f  V\n", sV.avg(), sV.lo(), sV.hi());
  Serial.printf("Temperature moy=%7.1f  min=%7.1f  max=%7.1f  C\n", sT.avg(), sT.lo(), sT.hi());

  sendLoRa();

  sI.reset(); sV.reset(); sT.reset();
  framesInWindow = 0;
  windowAlarmFlags = 0;
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32 #1 : passerelle CAN -> LoRa ===");

  pinMode(ALARM_PIN, OUTPUT);
  digitalWrite(ALARM_PIN, LOW);

  if (canInit()) Serial.println("CAN OK (500 kbit/s)");
  else           Serial.println("CAN ERREUR d'initialisation");

  loraOk = loraInit();
  if (loraOk) Serial.printf("LoRa OK (%.0f MHz, SF%d, BW %.0f kHz, %d dBm)\n",
                            LORA_FREQ / 1E6, LORA_SF, LORA_BW / 1E3, LORA_TX_DBM);
  else        Serial.println("LoRa ERREUR (verifier cablage et antenne)");

  lastRx = millis();
  tWindow = millis();
}

void loop() {
  canCheck();

  twai_message_t m;
  while (twai_receive(&m, pdMS_TO_TICKS(5)) == ESP_OK) {
    handleFrame(m);
  }

  if (millis() - lastRx > CAN_TIMEOUT_MS) raiseAlarm(AL_CAN_TIMEOUT);

  updateAlarmOutput();

  if (millis() - tWindow >= WINDOW_MS) {
    tWindow = millis();
    endWindow();
  }
}
