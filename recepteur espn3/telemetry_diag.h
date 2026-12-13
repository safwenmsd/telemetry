// On-device diagnostic: 7 streaming features -> tiny autoencoder -> alarm.
// Call update() once per second with the latest voltage (V), current (A), temperature (C).
#pragma once
#include <math.h>
#include <stdint.h>
#include "model_params.h"
struct DiagResult {
  float score;        // reconstruction error of the autoencoder
  bool  alarm_model;  // score above the calibrated threshold
  bool  alarm_rules;  // fixed limits: temperature, voltage, current
  bool  ready;        // false during the first DIAG_WARMUP seconds
  bool  alarm;        // (alarm_model || alarm_rules) && ready
};

class TelemetryDiag {
 public:
  TelemetryDiag() { reset(); }

  void reset() {
    k_ = 0; ewV_ = ewT_ = t0_ = 0.0f;
    for (int j = 0; j < DIAG_W; j++) vb_[j] = ib_[j] = tb_[j] = 0.0f;
  }

  DiagResult update(float v, float i, float t) {
    const int slot = (int)(k_ % DIAG_W);
    const int n = (k_ + 1 < (uint32_t)DIAG_W) ? (int)(k_ + 1) : DIAG_W;

    // slow averages (recursive filter) and the temperature W seconds ago
    float tOld;
    if (k_ == 0) { ewV_ = v; ewT_ = t; t0_ = t; tOld = t; }
    else {
      ewV_ += DIAG_ALPHA * (v - ewV_);
      ewT_ += DIAG_ALPHA * (t - ewT_);
      tOld = (k_ >= (uint32_t)DIAG_W) ? tb_[slot] : t0_;
    }
    vb_[slot] = v; ib_[slot] = i; tb_[slot] = t;

    // statistics over the last n samples (n = W once the buffer is full)
    float vMin = vb_[0], iMin = ib_[0], vSum = 0, iSum = 0;
    for (int j = 0; j < n; j++) {
      if (vb_[j] < vMin) vMin = vb_[j];
      if (ib_[j] < iMin) iMin = ib_[j];
      vSum += vb_[j]; iSum += ib_[j];
    }
    const float vMean = vSum / n, iMean = iSum / n;
    float vVar = 0, iVar = 0;
    for (int j = 0; j < n; j++) {
      vVar += (vb_[j] - vMean) * (vb_[j] - vMean);
      iVar += (ib_[j] - iMean) * (ib_[j] - iMean);
    }
    const float vStd = (n > 1) ? sqrtf(vVar / (n - 1)) : 0.0f;
    const float iStd = (n > 1) ? sqrtf(iVar / (n - 1)) : 0.0f;

    // the 7 features, in the same order as export_model.py
    float f[DIAG_N_FEAT] = { vMin - ewV_, vStd, iMean, iStd, iMin, t - ewT_, t - tOld };

    // standardize -> hidden layer (tanh) -> output layer -> mean squared error
    float x[DIAG_N_FEAT], h[DIAG_N_HID];
    for (int a = 0; a < DIAG_N_FEAT; a++) x[a] = (f[a] - DIAG_MEAN[a]) / DIAG_SCALE[a];
    for (int j = 0; j < DIAG_N_HID; j++) {
      float s = DIAG_B1[j];
      for (int a = 0; a < DIAG_N_FEAT; a++) s += x[a] * DIAG_W1[a][j];
      h[j] = tanhf(s);
    }
    float err = 0;
    for (int a = 0; a < DIAG_N_FEAT; a++) {
      float o = DIAG_B2[a];
      for (int j = 0; j < DIAG_N_HID; j++) o += h[j] * DIAG_W2[j][a];
      err += (o - x[a]) * (o - x[a]);
    }

    DiagResult r;
    r.score = err / DIAG_N_FEAT;
    r.alarm_model = r.score > DIAG_THRESHOLD;
    r.alarm_rules = (t > DIAG_T_MAX) || (v < DIAG_V_MIN) || (i < DIAG_I_MIN);
    r.ready = k_ >= (uint32_t)DIAG_WARMUP;
    r.alarm = r.ready && (r.alarm_model || r.alarm_rules);
    k_++;
    return r;
  }

 private:
  uint32_t k_;
  float ewV_, ewT_, t0_;
  float vb_[DIAG_W], ib_[DIAG_W], tb_[DIAG_W];
};
