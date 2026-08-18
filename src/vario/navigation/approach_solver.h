#pragma once

// Pure geometry and energy maths for the landing approach.
//
// This header deliberately has NO Arduino, FreeRTOS or hardware dependencies so it can be
// compiled and exercised on its own.  Everything that touches sensors, storage or the display
// lives in landing_assist / landing_plan / height_reference.
//
// Conventions used throughout:
//   * Positions are metres in a local east/north frame whose origin is the landing point.
//   * Bearings are radians "east of North" (clockwise from north), matching wind_estimate.
//   * Vertical speeds are m/s, positive UP.  Sink rates are quoted positive DOWN.

#include <math.h>
#include <stdint.h>

namespace landing {

  // ============================ basic vector maths ============================

  struct Vec2 {
    float x = 0;  // east, metres
    float y = 0;  // north, metres
  };

  inline Vec2 operator+(const Vec2& a, const Vec2& b) { return Vec2{a.x + b.x, a.y + b.y}; }
  inline Vec2 operator-(const Vec2& a, const Vec2& b) { return Vec2{a.x - b.x, a.y - b.y}; }
  inline Vec2 operator*(const Vec2& a, float s) { return Vec2{a.x * s, a.y * s}; }
  inline float dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
  inline float lengthOf(const Vec2& a) { return sqrtf(a.x * a.x + a.y * a.y); }

  // Rotate 90 degrees counter-clockwise (a left turn when viewed from above).
  inline Vec2 perpLeft(const Vec2& a) { return Vec2{-a.y, a.x}; }

  // Rotate counter-clockwise by an arbitrary angle (a left turn for positive radians).
  inline Vec2 rotate(const Vec2& a, float radians) {
    const float s = sinf(radians);
    const float c = cosf(radians);
    return Vec2{a.x * c - a.y * s, a.x * s + a.y * c};
  }

  // Unit vector pointing along a bearing measured in radians east of north.
  inline Vec2 unitFromBearing(float bearingRad) { return Vec2{sinf(bearingRad), cosf(bearingRad)}; }

  // Bearing (radians east of north, in [0, 2pi)) of a vector.
  float bearingOf(const Vec2& v);

  // Smallest signed difference a - b, wrapped to [-pi, pi].
  float wrapAngle(float radians);

  // ============================ glide model ============================

  // Sink rate as a function of airspeed, as a pair of quadratics joined at the minimum-sink
  // speed.  The seeded defaults describe a typical EN-B wing at ordinary loading; the only
  // parameter learned in flight is minSinkMps, which shifts the whole curve up or down.
  //
  // Fitting all five parameters against noisy in-flight samples would let a bad few minutes
  // produce a physically silly curve, so we deliberately learn one well-conditioned number and
  // keep the shape fixed.
  struct GlidePolar {
    static constexpr float DEFAULT_MIN_SINK_SPEED_MPS = 8.5f;
    static constexpr float DEFAULT_MIN_SINK_MPS = 1.00f;

    // Shape coefficients.  Chosen so the seeded curve passes through roughly
    // (7.0, 1.50), (8.5, 1.00), (10.0, 1.10), (12.0, 1.40) and (14.0, 1.90) m/s.
    static constexpr float SLOW_QUADRATIC = 0.2222f;
    static constexpr float FAST_LINEAR = 0.0303f;
    static constexpr float FAST_QUADRATIC = 0.02424f;

    // Range of airspeeds the pilot can actually select.
    static constexpr float DEEP_BRAKE_MPS = 7.0f;
    static constexpr float FULL_BAR_MPS = 14.0f;

    // Bounds on what learning may conclude.
    static constexpr float MIN_LEARNED_SINK_MPS = 0.70f;
    static constexpr float MAX_LEARNED_SINK_MPS = 1.80f;

    float minSinkSpeedMps = DEFAULT_MIN_SINK_SPEED_MPS;
    float minSinkMps = DEFAULT_MIN_SINK_MPS;

    // Sink rate (positive down, m/s) at the given airspeed.
    float sinkAt(float airspeedMps) const;

    // Fold one straight-glide observation into the learned minimum sink.  Samples taken while
    // turning or while the air is obviously moving must be filtered out by the caller.
    void learn(float airspeedMps, float observedSinkMps, float weight);

    // True once enough samples have been folded in for the curve to beat the seeded defaults.
    bool isLearned() const { return learnedSamples_ >= LEARNED_SAMPLE_TARGET; }
    uint16_t learnedSamples() const { return learnedSamples_; }
    void resetLearning();

   private:
    static constexpr uint16_t LEARNED_SAMPLE_TARGET = 120;
    uint16_t learnedSamples_ = 0;
  };

  // The discrete speed settings the assistant is willing to ask for.
  enum class SpeedSetting : uint8_t {
    FullBrake = 0,
    Brake = 1,
    HandsUp = 2,
    Bar = 3,
    FullBar = 4,
    Count = 5,
  };

  // Airspeed associated with a speed setting for the given polar.
  float airspeedFor(const GlidePolar& polar, SpeedSetting setting);

  // ============================ air mass ============================

  // Vertical motion of the air itself, derived by subtracting the polar from the measured climb.
  //
  // The asymmetry here is the single most safety-relevant decision in the whole feature: sink is
  // believed in full because it usually persists, while lift is discounted and decays to nothing
  // over the prediction horizon because a thermal may well not still be there.  Planning on lift
  // that evaporates leaves you low, and low is the one error a paraglider cannot undo.
  struct AirMass {
    static constexpr float CLAMP_MPS = 1.5f;
    static constexpr float LIFT_CREDIT = 0.5f;
    static constexpr float LIFT_DECAY_S = 45.0f;

    float wAirMps = 0;  // positive = rising air

    // Mean vertical air motion to assume over the next `seconds` of flight.
    float expectedOver(float seconds) const;
  };

  // ============================ circuit geometry ============================

  // There is no phase machine any more, and that is the point.  Recognising "downwind" or "base"
  // meant matching the pilot against a rectangle the vario had drawn -- within 120 m and 50
  // degrees -- and a real approach does not oblige.  Replayed against a recorded winch flight the
  // old machine never left its holding state once in five minutes, so every cue it owned was dead
  // and the one number it did show answered a question nobody had asked.
  //
  // What survives is the only thing that is true regardless of how the pilot chooses to fly: to
  // land into wind at the target you must arrive at the base turn with enough height to fly the
  // base leg and the final leg.  Everything above that is surplus to be spent, and how you spend
  // it -- circles, S-turns, a longer run in -- is your business.

  // The circuit in the landing point's local frame.  The landing point itself is the origin.
  //
  // The pattern is three legs and two corners: a straight entry leg from wherever the glider is
  // right now, a 90 degree turn onto a base leg of a fixed length, and another 90 degree turn
  // onto a final leg of a fixed length ending on the target.  Only the entry leg's length is
  // free.  Nothing here is aligned to the wind: two right angles and two fixed lengths already
  // pin the whole shape down, and the one remaining freedom -- which way the pattern points -- is
  // spent making the entry leg start at the glider.
  //
  // The consequence, which is the point of building it this way, is that the pattern is a plan
  // the pilot can fly *from here* rather than a rectangle drawn in a field they would first have
  // to go and find.  The consequence to be aware of is that the final direction is now the
  // reciprocal of the direction the glider arrives from, so arriving downwind of the field means
  // being shown a downwind landing.  Where terrain or habit fixes the approach, a plan file with
  // a fixed approach bearing or drawn nodes still overrides all of this.
  struct Circuit {
    // Direction of travel on final approach (into wind, unless the plan fixes it).
    Vec2 finalDir{0, 1};
    bool leftCircuit = true;

    Vec2 finalEntry{0, 0};  // F, on the approach axis one final leg back from the target
    Vec2 baseEntry{0, 0};   // B, one base leg out to the circuit side of F

    // Direction of travel along the base leg (B -> F).
    Vec2 baseDir() const;
    // Direction the entry leg runs when it is flown as a textbook downwind: the reverse of final.
    Vec2 downwindDir() const { return Vec2{-finalDir.x, -finalDir.y}; }

    float finalLengthM() const { return lengthOf(finalEntry); }
    float baseLengthM() const { return lengthOf(finalEntry - baseEntry); }
  };

  struct CircuitSpec {
    // Both legs in metres, and deliberately not in seconds of flight.  A leg sized by time
    // stretches in nil wind and collapses in a blow, so the picture the pilot learns to read is
    // never the same picture twice.  Ninety metres is a leg an ordinary wing flies in fifteen to
    // twenty seconds -- long enough to settle on it and see the sink, short enough that being
    // wrong about the wind costs metres and not tens of them.
    float finalM = 90.0f;
    float baseM = 90.0f;
  };

  // Build the base and final legs around the origin for the given approach direction.  Wind and
  // airspeed do not enter into it: the legs are fixed lengths.
  Circuit generateCircuit(const Vec2& finalDir, bool leftCircuit, const CircuitSpec& spec);

  // Direction of the final leg for the pattern whose entry leg starts at `pos`.
  //
  // Two right angles make the entry leg the reciprocal of the final leg, and the base leg then
  // has to lie exactly spec.baseM to the circuit side of the entry track.  So the entry track is
  // the line through the glider that passes the target at that distance abeam, and the base turn
  // is spec.finalM further along it.  That is one equation and one unknown, and it has two
  // solutions: one heading toward the field and one away from it, the second of which is only
  // meaningful when the glider is already alongside the target.
  //
  // `reference` picks between them -- pass the entry direction from the previous update, or the
  // glider's ground track the first time.  Flying the entry leg reproduces the same answer every
  // update, so the pattern holds still underneath the glider instead of swinging as it closes in.
  // Once the base turn is reached the construction has nothing left to say (the cross-track
  // distance it solves for is being flown away) and the caller must hold the pattern it has.
  //
  // Returns false only when the glider is on top of the target, where no pattern means anything.
  bool patternApproachDir(const Vec2& pos, bool leftCircuit, const CircuitSpec& spec,
                          const Vec2& reference, Vec2& finalDirOut, float& entryLengthMOut);

  // ============================ turn cost ============================

  struct TurnModel {
    static constexpr float GRAVITY = 9.80665f;
    float bankRad = 0.5236f;  // 30 degrees

    // Radius of a level turn at the given airspeed.
    float radiusM(float airspeedMps) const;
    // Height lost in one 90 degree turn.  The corner the turn cuts off is second order and is
    // deliberately not credited back.
    float quarterTurnLossM(float airspeedMps, float sinkMps) const;
  };

  // ============================ the path walk ============================

  struct LegSolution {
    float lengthM = 0;
    float groundSpeedMps = 0;
    float timeS = 0;
    float heightLossM = 0;
    bool reachable = true;
  };

  struct ApproachSolution {
    bool valid = false;  // false when some leg cannot be tracked at all
    float heightRequiredM = 0;
    float timeToLandS = 0;
    // Glide ratio over the ground on the final leg, which is also the sensitivity of the
    // touchdown estimate to height error.
    float finalGroundGlide = 0;
    float finalDistanceM = 0;
    uint8_t remainingTurns = 0;

    // Distance from the glider to the point where it joins the drawn path.  Zero once it is
    // tracking it; otherwise the measure of how much of this answer is a guess about how the
    // join gets flown, which the touchdown band is widened by.
    float offPathM = 0;

    // Where the entry leg ends: the point on the base or final leg the glider is flown to.  The
    // display draws its dashed plan through this, so the picture and the height figure can never
    // disagree about the route.
    Vec2 joinPoint{0, 0};
    bool joinOnBase = false;  // true while the base leg is still ahead

    // Where the glider itself sits relative to each leg, which is a different question from where
    // it joins: the join is a plan, these are observations, and they are what tells the assistant
    // the pilot has actually got onto base or onto final.
    float distanceToBaseM = 0;   // to the base leg as a segment
    float distanceToFinalM = 0;  // to the final leg as a segment
    float alongBaseM = 0;        // metres along the base leg, from the base turn

    // True once the glider is on the final leg rather than still running in to it.
    bool established = false;
  };

  // Solve one leg: how long it takes and how much height it costs to fly `lengthM` along `dir`.
  LegSolution solveLeg(const Vec2& dir, float lengthM, float airspeedMps, const Vec2& windVectorMps,
                       const GlidePolar& polar, const AirMass& air);

  // Height needed to land at the target from `pos`: run in from here to the point where the
  // glider joins the pattern, then fly what is left of it -- base, then final.
  //
  // Defined from anywhere, at any height, without asking what the pilot is doing, which is what
  // makes it usable on a real approach.  The join is found by projecting onto the base leg and
  // clamping, which keeps the answer continuous: a glider out in the circuit joins at the base
  // turn and pays both legs, one part way down base pays what is left of base plus all of final,
  // and one that is past the base leg entirely pays only the final metres still ahead.  Nothing
  // steps as it crosses from one case to the next.
  //
  // `skipBase` costs the direct route to the final leg instead, and exists because the base turn
  // stops being real at some point: a glider a hundred metres out and pointing at the field is
  // going to fly in, and charging it a dogleg out to a corner it has no time for makes the
  // targeting worse rather than safer.  The caller decides when that point has been reached.
  ApproachSolution solveApproach(const Vec2& pos, const Circuit& circuit, float airspeedMps,
                                 const Vec2& windVectorMps, const GlidePolar& polar,
                                 const AirMass& air, const TurnModel& turns,
                                 bool skipBase = false);

  // ============================ derived guidance ============================

  // Where the glider will actually reach the ground, as a signed distance along the final leg
  // relative to the target.  Positive means long (overflying), negative means short.
  //
  // Falls straight out of the solution: any height left over at the target is spent extending
  // the final leg at the ground glide ratio, and any shortfall is made up the same way.
  inline float touchdownErrorM(float heightAboveLzM, const ApproachSolution& solution) {
    if (!solution.valid) return 0;
    return (heightAboveLzM - solution.heightRequiredM) * solution.finalGroundGlide;
  }

  struct GlideEnvelope {
    bool valid = false;
    float minGroundGlide = 0;  // steepest available path over the ground
    float maxGroundGlide = 0;  // flattest available path over the ground
    SpeedSetting steepest = SpeedSetting::FullBrake;
    SpeedSetting flattest = SpeedSetting::HandsUp;
    float groundGlide[static_cast<uint8_t>(SpeedSetting::Count)] = {0};
  };

  // Ground glide ratio available at each speed setting for a given track direction.  Into wind
  // the flattest option is usually speedbar; downwind it is usually minimum sink.  Deep brake is
  // the steepest option either way, which is why the assistant evaluates the whole curve instead
  // of assuming "more brake means a flatter glide".
  GlideEnvelope solveEnvelope(const Vec2& trackDir, const Vec2& windVectorMps,
                              const GlidePolar& polar, const AirMass& air);

  // Speed setting whose ground glide best matches `requiredGroundGlide`.
  SpeedSetting bestSettingFor(const GlideEnvelope& envelope, float requiredGroundGlide);

  // ============================ helpers ============================

  // Project a geographic offset into the local metre frame around a reference latitude.
  Vec2 offsetFromLatLon(double lat, double lon, double refLat, double refLon);
  void latLonFromOffset(const Vec2& offset, double refLat, double refLon, double* lat, double* lon);

  inline float clampf(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
  }

}  // namespace landing
