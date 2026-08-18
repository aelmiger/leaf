#include "navigation/approach_solver.h"

namespace landing {

  namespace {
    constexpr float PI_F = 3.14159265358979f;
    constexpr float TWO_PI_F = 6.28318530717959f;
    constexpr double METERS_PER_DEG_LAT = 111320.0;

    // Ground glide is reported as a ratio; cap it so a leg flown in net lift cannot produce an
    // infinite (or negative) glide and poison everything downstream.
    constexpr float MAX_GROUND_GLIDE = 40.0f;
    constexpr float MIN_USEFUL_GROUND_SPEED = 0.5f;

    // Heading change below which joining a leg is a nudge rather than a turn, and so costs
    // nothing in the walk.  20 degrees: less than that and the glider is already tracking the leg
    // to within the accuracy of everything else in this calculation.
    constexpr float JOIN_TURN_RAD = 0.349f;

    float groundGlideFrom(const LegSolution& leg) {
      if (!leg.reachable || leg.timeS <= 0) return 0;
      const float sinkMps = leg.heightLossM / leg.timeS;
      if (sinkMps <= 0.05f) return MAX_GROUND_GLIDE;
      return clampf(leg.groundSpeedMps / sinkMps, 0.0f, MAX_GROUND_GLIDE);
    }
  }  // namespace

  // ============================ basic vector maths ============================

  float bearingOf(const Vec2& v) {
    if (v.x == 0 && v.y == 0) return 0;
    float bearing = atan2f(v.x, v.y);
    if (bearing < 0) bearing += TWO_PI_F;
    return bearing;
  }

  float wrapAngle(float radians) {
    while (radians > PI_F) radians -= TWO_PI_F;
    while (radians < -PI_F) radians += TWO_PI_F;
    return radians;
  }

  // ============================ glide model ============================

  float GlidePolar::sinkAt(float airspeedMps) const {
    const float v = clampf(airspeedMps, DEEP_BRAKE_MPS - 1.5f, FULL_BAR_MPS + 1.5f);
    if (v < minSinkSpeedMps) {
      const float d = minSinkSpeedMps - v;
      return minSinkMps + SLOW_QUADRATIC * d * d;
    }
    const float d = v - minSinkSpeedMps;
    return minSinkMps + FAST_LINEAR * d + FAST_QUADRATIC * d * d;
  }

  void GlidePolar::learn(float airspeedMps, float observedSinkMps, float weight) {
    if (!(airspeedMps > DEEP_BRAKE_MPS - 1.0f) || !(airspeedMps < FULL_BAR_MPS + 1.0f)) return;
    if (!(observedSinkMps > 0.2f) || !(observedSinkMps < 4.0f)) return;
    if (!(weight > 0)) return;

    // The shape of the curve is fixed, so only its vertical offset is inferred.
    const float shape = sinkAt(airspeedMps) - minSinkMps;
    const float implied =
        clampf(observedSinkMps - shape, MIN_LEARNED_SINK_MPS, MAX_LEARNED_SINK_MPS);
    const float alpha = clampf(weight / 200.0f, 0.0f, 0.05f);
    minSinkMps += alpha * (implied - minSinkMps);
    if (learnedSamples_ < 0xFFFF) learnedSamples_++;
  }

  void GlidePolar::resetLearning() {
    minSinkSpeedMps = DEFAULT_MIN_SINK_SPEED_MPS;
    minSinkMps = DEFAULT_MIN_SINK_MPS;
    learnedSamples_ = 0;
  }

  float airspeedFor(const GlidePolar& polar, SpeedSetting setting) {
    switch (setting) {
      case SpeedSetting::FullBrake:
        return GlidePolar::DEEP_BRAKE_MPS;
      case SpeedSetting::Brake:
        return polar.minSinkSpeedMps;
      case SpeedSetting::HandsUp:
        return polar.minSinkSpeedMps + 1.5f;
      case SpeedSetting::Bar:
        return polar.minSinkSpeedMps + 3.5f;
      case SpeedSetting::FullBar:
      default:
        return GlidePolar::FULL_BAR_MPS;
    }
  }

  // ============================ air mass ============================

  float AirMass::expectedOver(float seconds) const {
    const float w = clampf(wAirMps, -CLAMP_MPS, CLAMP_MPS);

    // Sink is believed in full: it usually persists, and planning for it makes the assistant
    // call turns early, which is the safe direction to be wrong in.
    if (w <= 0) return w;

    // Lift is discounted immediately and then decays linearly to nothing over the horizon.  The
    // value returned is the mean over the requested interval.
    const float credited = w * LIFT_CREDIT;
    if (seconds <= 0) return credited;
    if (seconds <= LIFT_DECAY_S) return credited * (1.0f - seconds / (2.0f * LIFT_DECAY_S));
    return credited * LIFT_DECAY_S / (2.0f * seconds);
  }

  // ============================ circuit geometry ============================

  Vec2 Circuit::baseDir() const {
    // A left-hand circuit turns left from downwind onto base and left again onto final, which
    // puts the base leg 90 degrees clockwise from the final direction.
    if (leftCircuit) return Vec2{finalDir.y, -finalDir.x};
    return perpLeft(finalDir);
  }

  Circuit generateCircuit(const Vec2& finalDir, bool leftCircuit, const CircuitSpec& spec) {
    Circuit circuit;
    const float len = lengthOf(finalDir);
    circuit.finalDir = len > 0.001f ? Vec2{finalDir.x / len, finalDir.y / len} : Vec2{0, 1};
    circuit.leftCircuit = leftCircuit;

    const float finalLenM = fmaxf(spec.finalM, 10.0f);
    const float baseLenM = fmaxf(spec.baseM, 10.0f);

    circuit.finalEntry = circuit.finalDir * -finalLenM;
    circuit.baseEntry = circuit.finalEntry - circuit.baseDir() * baseLenM;
    return circuit;
  }

  bool patternApproachDir(const Vec2& pos, bool leftCircuit, const CircuitSpec& spec,
                          const Vec2& reference, Vec2& finalDirOut, float& entryLengthMOut) {
    const Vec2 toTarget = Vec2{0, 0} - pos;
    const float rangeM = lengthOf(toTarget);
    if (rangeM < 1.0f) return false;
    const Vec2 targetDir = toTarget * (1.0f / rangeM);

    // A left-hand pattern turns left onto base, so the target has to sit to the left of the entry
    // track; a right-hand one puts it to the right.  Signing the angle is the whole difference.
    const float side = leftCircuit ? 1.0f : -1.0f;

    // Angle between the entry track and the target.  Inside the base distance there is no track
    // that passes the target that far abeam at all, so the sine clamps and the pattern degrades
    // to flying across the target -- which is only ever reached at a height where the pattern has
    // stopped meaning anything anyway.
    const float acuteRad = asinf(clampf(spec.baseM / rangeM, 0.0f, 1.0f));

    const float refLen = lengthOf(reference);
    const Vec2 ref = refLen > 0.001f ? reference * (1.0f / refLen) : targetDir;

    bool found = false;
    float bestScore = 0;
    Vec2 bestEntry = targetDir;
    float bestEntryM = 0;

    for (uint8_t branch = 0; branch < 2; branch++) {
      const float psi = side * (branch == 0 ? acuteRad : PI_F - acuteRad);
      const Vec2 entryDir = rotate(targetDir, -psi);
      // The base turn sits one final leg past the point of closest approach, so a negative
      // length means that turn is already behind the glider and this branch is not flyable.
      const float entryM = dot(toTarget, entryDir) + spec.finalM;
      if (entryM < 0) continue;
      const float score = dot(entryDir, ref);
      if (!found || score > bestScore) {
        found = true;
        bestScore = score;
        bestEntry = entryDir;
        bestEntryM = entryM;
      }
    }

    if (!found) {
      // Past both base turns: hold the shape and let the entry leg collapse to nothing.
      bestEntry = rotate(targetDir, -side * acuteRad);
      bestEntryM = 0;
    }

    finalDirOut = Vec2{-bestEntry.x, -bestEntry.y};
    entryLengthMOut = bestEntryM;
    return true;
  }

  // ============================ turn cost ============================

  float TurnModel::radiusM(float airspeedMps) const {
    const float tanBank = tanf(clampf(bankRad, 0.087f, 1.05f));
    return airspeedMps * airspeedMps / (GRAVITY * tanBank);
  }

  float TurnModel::quarterTurnLossM(float airspeedMps, float sinkMps) const {
    const float bank = clampf(bankRad, 0.087f, 1.05f);
    const float tanBank = tanf(bank);
    const float rateRadPerS = GRAVITY * tanBank / fmaxf(airspeedMps, 1.0f);
    if (rateRadPerS <= 0) return 0;
    const float seconds = (PI_F * 0.5f) / rateRadPerS;
    // Load factor 1/cos(bank) raises sink by roughly cos(bank)^-1.5.
    const float loadedSink = sinkMps / powf(cosf(bank), 1.5f);

    // Only the *excess* sink of being banked is charged here.  The walk already costs the distance
    // flown through the corner as two straight legs at cruise sink -- an over-estimate to begin
    // with, since the arc cuts the corner off -- so charging the full banked sink on top counted
    // the turn a second time.  Two of those was ten metres of phantom height on a downwind leg,
    // which came out on the display as a forty-metre SHORT while the glider was dead on profile.
    return fmaxf(loadedSink - sinkMps, 0.0f) * seconds;
  }

  // ============================ the path walk ============================

  LegSolution solveLeg(const Vec2& dir, float lengthM, float airspeedMps, const Vec2& windVectorMps,
                       const GlidePolar& polar, const AirMass& air) {
    LegSolution leg;
    leg.lengthM = fmaxf(lengthM, 0.0f);

    const float dirLen = lengthOf(dir);
    if (dirLen < 0.001f) {
      leg.reachable = false;
      return leg;
    }
    const Vec2 unit{dir.x / dirLen, dir.y / dirLen};

    // Wind triangle: the across-track component of the wind must be cancelled by crabbing, and
    // whatever airspeed is left over is what drives us along the track.
    const float wPerp = dot(windVectorMps, perpLeft(unit));
    const float remaining = airspeedMps * airspeedMps - wPerp * wPerp;
    if (remaining <= 0) {
      leg.reachable = false;  // cannot hold this track at all
      return leg;
    }

    leg.groundSpeedMps = dot(windVectorMps, unit) + sqrtf(remaining);
    if (leg.groundSpeedMps <= MIN_USEFUL_GROUND_SPEED) {
      leg.reachable = false;
      return leg;
    }

    leg.timeS = leg.lengthM / leg.groundSpeedMps;
    const float sinkMps = polar.sinkAt(airspeedMps) - air.expectedOver(leg.timeS);
    leg.heightLossM = sinkMps * leg.timeS;
    return leg;
  }

  ApproachSolution solveApproach(const Vec2& pos, const Circuit& circuit, float airspeedMps,
                                 const Vec2& windVectorMps, const GlidePolar& polar,
                                 const AirMass& air, const TurnModel& turns, bool skipBase) {
    ApproachSolution solution;

    const Vec2 finalDir = circuit.finalDir;
    const Vec2 baseDir = circuit.baseDir();
    const float finalLengthM = circuit.finalLengthM();
    const float baseLengthM = circuit.baseLengthM();

    // Nearest point on the final leg, as a distance back from the target along the approach axis.
    // Clamping to the leg is what turns "which leg am I on" from a decision into arithmetic.
    const float alongFinal = clampf(-dot(pos, finalDir), 0.0f, finalLengthM);
    const Vec2 joinFinal = finalDir * -alongFinal;
    solution.distanceToFinalM = lengthOf(joinFinal - pos);

    // Where the glider sits along the base leg, measured forward from the base turn.
    const float alongBase = clampf(dot(pos - circuit.baseEntry, baseDir), 0.0f, baseLengthM);
    const Vec2 joinBase = circuit.baseEntry + baseDir * alongBase;
    solution.distanceToBaseM = lengthOf(joinBase - pos);
    solution.alongBaseM = alongBase;

    // The base turn is not optional, and picking whichever leg happens to be nearer would make it
    // so: an entry leg longer than the final leg puts the glider closer to the final axis than to
    // its own base turn, and the answer would quietly cut the corner the pattern exists to fly.
    // So the base leg is joined whenever any of it is still ahead, and only a glider that has run
    // off the end of it -- or a caller that has decided this one is going straight in -- goes
    // directly to final.
    solution.joinOnBase = !skipBase && (baseLengthM - alongBase) > 0.5f;
    const Vec2 join = solution.joinOnBase ? joinBase : joinFinal;
    const Vec2 nextLegDir = solution.joinOnBase ? baseDir : finalDir;
    const float baseRemainingM = solution.joinOnBase ? baseLengthM - alongBase : 0.0f;
    const float finalRemainingM = solution.joinOnBase ? finalLengthM : alongFinal;

    const Vec2 toJoin = join - pos;
    const float toJoinM = lengthOf(toJoin);
    solution.joinPoint = join;
    solution.offPathM = toJoinM;
    // On the final leg means on it, not merely lined up with it from half a kilometre out: the
    // axis is clamped at F, so a glider still short of the final entry joins there rather than
    // being counted as already flying the leg.
    solution.established = !solution.joinOnBase && -dot(pos, finalDir) <= finalLengthM + 1.0f;

    LegSolution entry;
    bool haveEntry = false;
    if (toJoinM > 1.0f) {
      entry = solveLeg(toJoin, toJoinM, airspeedMps, windVectorMps, polar, air);
      if (!entry.reachable) return solution;
      haveEntry = true;
    }

    LegSolution base;
    if (baseRemainingM > 0.5f) {
      base = solveLeg(baseDir, baseRemainingM, airspeedMps, windVectorMps, polar, air);
      if (!base.reachable) return solution;
    }

    const LegSolution finalLeg =
        solveLeg(finalDir, finalRemainingM, airspeedMps, windVectorMps, polar, air);
    if (!finalLeg.reachable) return solution;

    // Turns: one to roll out on whichever leg is being joined, and only if joining actually calls
    // for one, plus the base-to-final turn when the base leg is still ahead.
    solution.remainingTurns = 0;
    if (haveEntry && fabsf(wrapAngle(bearingOf(toJoin) - bearingOf(nextLegDir))) > JOIN_TURN_RAD) {
      solution.remainingTurns++;
    }
    if (baseRemainingM > 0.5f) solution.remainingTurns++;

    const float turnLoss =
        turns.quarterTurnLossM(airspeedMps, polar.sinkAt(airspeedMps)) * solution.remainingTurns;

    solution.heightRequiredM = (haveEntry ? entry.heightLossM : 0.0f) + base.heightLossM +
                               finalLeg.heightLossM + turnLoss;
    solution.timeToLandS = (haveEntry ? entry.timeS : 0.0f) + base.timeS + finalLeg.timeS;
    solution.finalDistanceM = finalRemainingM;
    solution.finalGroundGlide = groundGlideFrom(finalLeg);
    solution.valid = true;

    // A degenerate final leg (already over the target) leaves no glide to extrapolate with; fall
    // back to the still-air ratio so touchdown error stays finite.
    if (solution.finalGroundGlide <= 0) {
      const float sink = polar.sinkAt(airspeedMps);
      solution.finalGroundGlide =
          sink > 0.05f ? clampf(airspeedMps / sink, 0, MAX_GROUND_GLIDE) : 1;
    }
    return solution;
  }

  // ============================ derived guidance ============================

  GlideEnvelope solveEnvelope(const Vec2& trackDir, const Vec2& windVectorMps,
                              const GlidePolar& polar, const AirMass& air) {
    GlideEnvelope envelope;
    const uint8_t count = static_cast<uint8_t>(SpeedSetting::Count);

    bool any = false;
    for (uint8_t i = 0; i < count; i++) {
      const SpeedSetting setting = static_cast<SpeedSetting>(i);
      const float v = airspeedFor(polar, setting);
      // A nominal one-kilometre leg; only the ratio matters here, not the distance.
      const LegSolution leg = solveLeg(trackDir, 1000.0f, v, windVectorMps, polar, air);
      const float glide = groundGlideFrom(leg);
      envelope.groundGlide[i] = glide;
      if (glide <= 0) continue;

      if (!any) {
        envelope.minGroundGlide = glide;
        envelope.maxGroundGlide = glide;
        envelope.steepest = setting;
        envelope.flattest = setting;
        any = true;
        continue;
      }
      if (glide < envelope.minGroundGlide) {
        envelope.minGroundGlide = glide;
        envelope.steepest = setting;
      }
      if (glide > envelope.maxGroundGlide) {
        envelope.maxGroundGlide = glide;
        envelope.flattest = setting;
      }
    }

    envelope.valid = any;
    return envelope;
  }

  SpeedSetting bestSettingFor(const GlideEnvelope& envelope, float requiredGroundGlide) {
    if (!envelope.valid) return SpeedSetting::HandsUp;

    // Ground glide is not monotonic in airspeed: it climbs from deep brake to the best-glide
    // setting for the day and then falls away again as the extra speed stops paying for itself.
    // Into a headwind that puts full bar's glide *between* two slower settings, and a plain
    // nearest-match search then answers 4.3 with hands-up, 4.6 with full bar and 5.0 with bar --
    // the advice jumps forward past a setting and then back for a monotonically rising demand.
    // Searching only the rising branch, up to and including the flattest setting available, makes
    // the answer monotonic in what is being asked for.  Nothing beyond the flattest is ever the
    // right answer anyway: it costs speed and gives away glide.
    const uint8_t flattest = static_cast<uint8_t>(envelope.flattest);

    SpeedSetting best = envelope.flattest;
    float bestError = -1;
    for (uint8_t i = 0; i <= flattest; i++) {
      const float glide = envelope.groundGlide[i];
      if (glide <= 0) continue;
      const float error = fabsf(glide - requiredGroundGlide);
      if (bestError < 0 || error < bestError) {
        bestError = error;
        best = static_cast<SpeedSetting>(i);
      }
    }
    return best;
  }

  // ============================ helpers ============================

  Vec2 offsetFromLatLon(double lat, double lon, double refLat, double refLon) {
    const double metersPerDegLon = METERS_PER_DEG_LAT * cos(refLat * PI_F / 180.0);
    Vec2 offset;
    offset.x = static_cast<float>((lon - refLon) * metersPerDegLon);
    offset.y = static_cast<float>((lat - refLat) * METERS_PER_DEG_LAT);
    return offset;
  }

  void latLonFromOffset(const Vec2& offset, double refLat, double refLon, double* lat,
                        double* lon) {
    const double metersPerDegLon = METERS_PER_DEG_LAT * cos(refLat * PI_F / 180.0);
    if (lat) *lat = refLat + static_cast<double>(offset.y) / METERS_PER_DEG_LAT;
    if (lon) {
      *lon =
          metersPerDegLon > 1.0 ? refLon + static_cast<double>(offset.x) / metersPerDegLon : refLon;
    }
  }

}  // namespace landing
