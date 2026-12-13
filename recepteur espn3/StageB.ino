// STAGE B (v2): live sensors on the Serial Monitor.
// ESP32 reads the INA219 (voltage, current) and the DS18B20 (temperature) once per second,
// runs the diagnostic from telemetry_diag.h and prints the notifications.
//
// Wiring (ESP32 DevKit V1):
//   INA219 : VCC->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22
//            cell + -> fuse -> VIN+ ;  VIN- -> load resistor -> cell - ;  cell - also -> ESP32 GND
//   DS18B20: VCC->3V3, GND->GND, DATA->GPIO4, 4.7 kOhm resistor between DATA and 3V3
//
// Libraries to install in the Arduino IDE: Adafruit INA219, OneWire, DallasTemperature.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "telemetry_diag.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_ONEWIRE 4

// 0 = only the threshold rules raise ALARM messages (the model score is still printed).
// 1 = the autoencoder can raise alarms too. On a steady bench load it will probably fire
//     constantly, because it was trained on stop-and-go driving data from another cell.
#define USE_MODEL_ALARM 0

// Bench safety warnings: independent from the diagnostic, thresholds chosen for a small cell test.
#define WARN_V_LOW   3.2f    // V : cell nearly empty, stop the test
#define WARN_T_HOT   45.0f   // degC : cell or sensor too hot
#define WARN_I_HIGH  1.0f    // A : far above the expected load current, check for a short

Adafruit_INA219 ina;
OneWire oneWire(PIN_ONEWIRE);
DallasTemperature ds(&oneWire);
TelemetryDiag diag;

uint32_t nextTick = 0, seconds = 0, lastWarn = 0;
bool prevAlarm = false, wasReady = false;

void warnEvery10s(const char* msg) {
  if (seconds - lastWarn >= 10 || lastWarn == 0) {
    Serial.printf("WARN: %s\n", msg);
    lastWarn = seconds;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(PIN_SDA, PIN_SCL);
  if (!ina.begin()) {
    Serial.println("ERROR: INA219 not found, check SDA/SCL wires and 3V3/GND");
    while (true) delay(1000);
  }
  ds.begin();
  ds.setResolution(10);
  ds.setWaitForConversion(false);              // do not block the loop while converting
  ds.requestTemperatures();
  Serial.println("CSV,t_s,voltage_v,current_a,temp_c,score,model,rules,alarm,ready");
  Serial.printf("INFO: warm-up %d s, no ALARM messages before that. USE_MODEL_ALARM=%d\n",
                DIAG_WARMUP, USE_MODEL_ALARM);
  nextTick = millis() + 1000;
}

void loop() {
  if ((int32_t)(millis() - nextTick) < 0) return;
  nextTick += 1000;                            // exactly one sample per second

  // voltage at the cell side = bus voltage + voltage across the shunt
  float v = ina.getBusVoltage_V() + ina.getShuntVoltage_mV() / 1000.0f;
  // the model was trained with discharge = negative current, the INA219 reports it positive
  float i = -ina.getCurrent_mA() / 1000.0f;
  float t = ds.getTempCByIndex(0);             // result of the previous request
  ds.requestTemperatures();

  if (t < -100.0f) {                           // sensor missing or not ready
    Serial.println("WARN: DS18B20 read failed, sample skipped (check DATA wire and 4.7k resistor)");
    return;
  }

  DiagResult r = diag.update(v, i, t);
  seconds++;

  bool alarm = r.ready && (r.alarm_rules || (USE_MODEL_ALARM && r.alarm_model));
  Serial.printf("CSV,%lu,%.3f,%.3f,%.2f,%.4g,%d,%d,%d,%d\n",
                (unsigned long)seconds, v, i, t, r.score,
                r.alarm_model, r.alarm_rules, alarm, r.ready);

  if (r.ready && !wasReady) Serial.printf("INFO: warm-up finished at %lus, alarms are active\n", (unsigned long)seconds);
  wasReady = r.ready;

  if (alarm && !prevAlarm)
    Serial.printf("ALARM START at %lus  (model=%d rules=%d score=%.4g)\n",
                  (unsigned long)seconds, r.alarm_model, r.alarm_rules, r.score);
  if (!alarm && prevAlarm)
    Serial.printf("ALARM END at %lus\n", (unsigned long)seconds);
  prevAlarm = alarm;

  if (v < WARN_V_LOW)        warnEvery10s("cell voltage below 3.2 V, disconnect the load and stop the test");
  if (t > WARN_T_HOT)        warnEvery10s("temperature above 45 C, disconnect the load");
  if (fabsf(i) > WARN_I_HIGH) warnEvery10s("current above 1 A, check the wiring for a short");
}
