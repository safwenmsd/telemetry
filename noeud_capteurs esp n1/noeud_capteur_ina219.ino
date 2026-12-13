/*
  PARTIE 1 - NOEUD CAPTEUR (version INA219)
  ESP32 + INA219 (courant/tension) + DS18B20 (température) + SN65HVD230 (CAN)

  Envoie une trame CAN toutes les SEND_PERIOD_MS.
  Le format de la trame est IDENTIQUE à la version INA226 :
  la passerelle n'a donc rien à changer.

  FORMAT DE LA TRAME (ID = 0x100 + NODE_ID, 8 octets, big-endian)
  ---------------------------------------------------------------
  octets 0-1 : courant      int16   unité 0,01 A   (signé)
  octets 2-3 : tension      uint16  unité 0,01 V
  octets 4-5 : température  int16   unité 0,1 °C   (signé)
  octet  6   : compteur     uint8   +1 à chaque trame (détection des pertes)
  octet  7   : statut       bit0 = défaut INA219
                            bit1 = défaut DS18B20

  Bibliothèques (Gestionnaire de bibliothèques Arduino) :
    - Adafruit INA219  (+ Adafruit BusIO : "Install all")
    - OneWire          (Paul Stoffregen)
    - DallasTemperature (Miles Burton)

  Limites de l'INA219 : tension max 26 V, courant max environ 3,2 A
  avec le shunt de 0,1 ohm du module.
*/

#include <Wire.h>
#include <Adafruit_INA219.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "driver/twai.h"

// ---------------- Broches ----------------
#define CAN_TX_PIN   25
#define CAN_RX_PIN   26
#define I2C_SDA      21
#define I2C_SCL      22
#define ONEWIRE_PIN   4

// ---------------- Configuration ----------------
#define NODE_ID          0          // 0, 1, 2... si plusieurs nœuds
#define CAN_ID_BASE      0x100
#define SEND_PERIOD_MS   100        // 10 trames par seconde
#define DEBUG_PERIOD_MS  1000

// Bits de statut
#define ST_INA_FAULT     0x01
#define ST_TEMP_FAULT    0x02

Adafruit_INA219 ina;
OneWire oneWire(ONEWIRE_PIN);
DallasTemperature ds(&oneWire);

bool     inaOk = false;
bool     tempOk = false;
float    tempC = 0;
bool     tempPending = false;
uint32_t tTempReq = 0;
uint32_t tLastSend = 0;
uint32_t tLastDebug = 0;
uint8_t  counter = 0;

// ---------------- CAN ----------------
bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();   // identique sur tous les nœuds
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) return false;
  return true;
}

// Récupération automatique si le bus passe en erreur (bus-off)
void canCheck() {
  twai_status_info_t s;
  if (twai_get_status_info(&s) != ESP_OK) return;
  if (s.state == TWAI_STATE_BUS_OFF)      twai_initiate_recovery();
  else if (s.state == TWAI_STATE_STOPPED) twai_start();
}

// ---------------- Température (lecture non bloquante) ----------------
void updateTemp() {
  uint32_t now = millis();
  if (!tempPending) {
    ds.requestTemperatures();
    tTempReq = now;
    tempPending = true;
  } else if (now - tTempReq >= 800) {          // conversion 12 bits = 750 ms
    float t = ds.getTempCByIndex(0);
    tempOk = (t != DEVICE_DISCONNECTED_C);
    if (tempOk) tempC = t;
    tempPending = false;
  }
}

// ---------------- Envoi d'une trame ----------------
void sendFrame() {
  float i = 0, v = 0;
  uint8_t status = 0;

  if (inaOk) {
    float busV   = ina.getBusVoltage_V();          // mesurée côté charge (VIN-)
    float shuntmV = ina.getShuntVoltage_mV();
    v = busV + shuntmV / 1000.0f;                  // tension côté source (VIN+)
    i = ina.getCurrent_mA() / 1000.0f;             // A
  } else {
    status |= ST_INA_FAULT;
  }
  if (!tempOk) status |= ST_TEMP_FAULT;

  int16_t  i_raw = (int16_t) lroundf(constrain(i * 100.0f, -32768.0f, 32767.0f));
  uint16_t v_raw = (uint16_t)lroundf(constrain(v * 100.0f, 0.0f, 65535.0f));
  int16_t  t_raw = tempOk ? (int16_t)lroundf(constrain(tempC * 10.0f, -32768.0f, 32767.0f)) : 0;

  twai_message_t m = {};
  m.identifier       = CAN_ID_BASE + NODE_ID;
  m.data_length_code = 8;
  m.data[0] = (uint8_t)(i_raw >> 8);
  m.data[1] = (uint8_t)(i_raw & 0xFF);
  m.data[2] = (uint8_t)(v_raw >> 8);
  m.data[3] = (uint8_t)(v_raw & 0xFF);
  m.data[4] = (uint8_t)(t_raw >> 8);
  m.data[5] = (uint8_t)(t_raw & 0xFF);
  m.data[6] = counter++;
  m.data[7] = status;

  esp_err_t r = twai_transmit(&m, pdMS_TO_TICKS(20));

  if (millis() - tLastDebug >= DEBUG_PERIOD_MS) {
    tLastDebug = millis();
    Serial.printf("I=%.3f A  V=%.2f V  T=%.1f C  statut=0x%02X  envoi=%s\n",
                  i, v, tempC, status, (r == ESP_OK) ? "OK" : "ECHEC (aucun autre noeud sur le bus ?)");
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Noeud capteur (INA219) ===");

  // INA219
  Wire.begin(I2C_SDA, I2C_SCL);
  inaOk = ina.begin();
  if (inaOk) {
    ina.setCalibration_32V_2A();     // jusqu'à 26 V et environ 3,2 A (shunt 0,1 ohm)
    Serial.println("INA219 OK");
  } else {
    Serial.println("INA219 NON DETECTE (verifier SDA/SCL/alimentation 3V3)");
  }

  // DS18B20
  ds.begin();
  ds.setWaitForConversion(false);
  Serial.printf("DS18B20 detectes : %d\n", ds.getDeviceCount());

  // CAN
  if (canInit()) Serial.println("CAN OK (500 kbit/s)");
  else           Serial.println("CAN ERREUR d'initialisation");
}

void loop() {
  updateTemp();
  canCheck();

  if (millis() - tLastSend >= SEND_PERIOD_MS) {
    tLastSend = millis();
    sendFrame();
  }
}
