#pragma once

#include <Arduino.h>

// Fused altitude for the landing assistant.
//
// Neither sensor alone is good enough.  The barometer has excellent short-term precision and
// gives an essentially exact climb rate, but its absolute zero drifts with the weather.  GPS has
// a stable absolute reference and slow, wandering noise.  Blending them with a complementary
// filter - baro carries the fast component, GPS slowly corrects baro's zero point - gives an
// altitude that is both steady second to second and correct over an hour.
//
// Height above the landing point is then a difference between two readings of that fused
// altitude taken by the same device at the same site, which cancels most of the remaining
// common-mode GPS error.
class HeightReference {
 public:
  // Time constant of the GPS correction.  Long enough to reject GPS noise, short enough to
  // track realistic barometric drift.
  static constexpr float TAU_S = 45.0f;

  // Widen the reported uncertainty inside the wind-gradient layer, where the model is knowingly
  // incomplete.  See the tiered floor in landing_assist.
  static constexpr float GRADIENT_LAYER_M = 30.0f;
  static constexpr float GRADIENT_EXTRA_UNCERTAINTY_M = 4.0f;

  void reset();

  // Call at a steady rate while the assistant is running.
  void update(float dtSeconds);

  bool valid() const { return valid_; }

  // Fused altitude above mean sea level, metres.
  float fusedAltM() const { return fusedAltM_; }

  // One standard deviation of the fused altitude, metres.
  float uncertaintyM() const { return uncertaintyM_; }

  // Uncertainty to quote for a glider currently at `heightAboveGroundM`.
  float uncertaintyAtM(float heightAboveGroundM) const;

  // True once the GPS correction has had time to settle after a reset.
  bool settled() const { return settledSeconds_ >= TAU_S; }

 private:
  bool valid_ = false;
  bool haveBaro_ = false;
  float fusedAltM_ = 0;
  float lastBaroAltM_ = 0;
  float uncertaintyM_ = 15.0f;
  float settledSeconds_ = 0;
};

extern HeightReference heightReference;
