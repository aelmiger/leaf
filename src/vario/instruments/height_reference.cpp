#include "instruments/height_reference.h"

#include <math.h>

#include "instruments/baro.h"
#include "instruments/gps.h"

HeightReference heightReference;

namespace {
  constexpr float MIN_UNCERTAINTY_M = 1.5f;
  constexpr float MAX_UNCERTAINTY_M = 30.0f;
  // Uncertainty assumed when the receiver is not reporting a usable vertical error.
  constexpr float FALLBACK_ALT_ERROR_M = 8.0f;
}  // namespace

void HeightReference::reset() {
  valid_ = false;
  haveBaro_ = false;
  fusedAltM_ = 0;
  lastBaroAltM_ = 0;
  uncertaintyM_ = MAX_UNCERTAINTY_M;
  settledSeconds_ = 0;
}

void HeightReference::update(float dtSeconds) {
  if (!(dtSeconds > 0)) return;

  const bool baroReady = baro.state() == Barometer::State::Ready;
  const float baroAltM = baroReady ? baro.altAdjusted() * 0.01f : 0.0f;

  // Step 1: follow the barometer exactly.  Only the change is used, so baro's absolute offset
  // never enters the estimate.
  if (baroReady) {
    if (haveBaro_) {
      fusedAltM_ += baroAltM - lastBaroAltM_;
    }
    lastBaroAltM_ = baroAltM;
    haveBaro_ = true;
  }

  // Step 2: pull slowly toward GPS, which owns the absolute reference.
  const bool gpsReady = gps.hasUsableFix() && gps.altitude.isValid();
  if (gpsReady) {
    const float gpsAltM = static_cast<float>(gps.altitude.meters());

    if (!valid_) {
      // First usable fix: adopt it outright rather than creeping toward it.
      fusedAltM_ = gpsAltM;
      valid_ = true;
      settledSeconds_ = 0;
    } else {
      const float k = dtSeconds / (TAU_S + dtSeconds);
      fusedAltM_ += k * (gpsAltM - fusedAltM_);
      settledSeconds_ += dtSeconds;
    }

    float altError = gps.fixInfo.altError;
    if (!(altError > 0.0f) || !(altError < 100.0f)) altError = FALLBACK_ALT_ERROR_M;

    // Averaging GPS over the filter's time constant beats a single fix, but only up to a point:
    // the slow-wandering part of GPS vertical error does not average away.
    const float averaged = altError * 0.6f;
    uncertaintyM_ = fmaxf(MIN_UNCERTAINTY_M, fminf(MAX_UNCERTAINTY_M, averaged));
  } else if (valid_) {
    // Coasting on the barometer alone: still perfectly usable, but the zero point starts to
    // drift again, so admit a little more doubt as time passes.
    uncertaintyM_ = fminf(MAX_UNCERTAINTY_M, uncertaintyM_ + 0.02f * dtSeconds);
    settledSeconds_ += dtSeconds;
  }
}

float HeightReference::uncertaintyAtM(float heightAboveGroundM) const {
  float uncertainty = uncertaintyM_;
  if (!settled()) uncertainty += 3.0f;

  // Inside the wind-gradient layer the touchdown model is knowingly incomplete.  The honest
  // response is to widen the band rather than to go quiet.
  if (heightAboveGroundM < GRADIENT_LAYER_M) {
    const float depth = fmaxf(0.0f, GRADIENT_LAYER_M - heightAboveGroundM) / GRADIENT_LAYER_M;
    uncertainty += GRADIENT_EXTRA_UNCERTAINTY_M * depth;
  }
  return fminf(uncertainty, MAX_UNCERTAINTY_M);
}
