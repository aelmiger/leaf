#include "navigation/landing_assist.h"

#include <math.h>
#include <stdio.h>

#include "instruments/baro.h"
#include "instruments/gps.h"
#include "instruments/height_reference.h"
#include "logging/log.h"
#include "ui/audio/sound_effects.h"
#include "ui/audio/speaker.h"
#include "ui/settings/settings.h"
#include "wind_estimate/wind_estimate.h"

namespace landing {

  LandingAssist landingAssist;

  namespace {
    // NB: Arduino.h already defines RAD_TO_DEG / DEG_TO_RAD as macros, so these need
    // distinct names.
    constexpr float DEG_PER_RAD = 57.2957795131f;
    constexpr float RAD_PER_DEG = 0.01745329252f;
    constexpr float TWO_PI_F = 6.28318530717959f;

    // Below this the "long/short" call is reported as ON rather than a number, because the
    // uncertainty band is wider than the error being reported.
    constexpr float MIN_REPORTABLE_ERROR_M = 10.0f;

    // Cue thresholds
    constexpr float SHORT_ALERT_M = 25.0f;
    constexpr float LONG_ALERT_M = 60.0f;

    float wrap180(float degrees) {
      while (degrees > 180.0f) degrees -= 360.0f;
      while (degrees < -180.0f) degrees += 360.0f;
      return degrees;
    }

    float normalizeAngle(float radians) {
      while (radians < 0) radians += TWO_PI_F;
      while (radians >= TWO_PI_F) radians -= TWO_PI_F;
      return radians;
    }
  }  // namespace

  // ============================ circle detector ============================

  void LandingAssist::CircleDetector::reset() {
    active = false;
    direction = 0;
    accumulatedDeg = 0;
    reversalDeg = 0;
    haveCourse = false;
    lastCourseDeg = 0;
    circleStartAltM = 0;
    lossPerCircleM = 0;
    secondsPerCircle = 0;
    circleStartMs = 0;
    completedCircles = 0;
    lastProgressMs = 0;
  }

  bool LandingAssist::CircleDetector::update(float courseDeg, float altM, uint32_t nowMs) {
    if (!haveCourse) {
      lastCourseDeg = courseDeg;
      circleStartAltM = altM;
      haveCourse = true;
      lastProgressMs = nowMs;
      circleStartMs = nowMs;
      return false;
    }

    const float delta = wrap180(courseDeg - lastCourseDeg);
    lastCourseDeg = courseDeg;

    // A jump that large between updates is GPS noise, not a manoeuvre.
    if (fabsf(delta) > 90.0f) return false;

    // Give up on a circle that has stalled: this is a turn that was abandoned.
    if (nowMs - lastProgressMs > 8000) {
      // The learned height and period survive -- they are still the best guess at what a circle
      // costs -- but the circle count does not.  It is what holds `active` true between one 360
      // and the next, and keeping it across an abandoned turn left the assistant reporting
      // CIRCLING for the rest of the flight, including all the way down final.
      const float keepLoss = lossPerCircleM;
      const float keepPeriod = secondsPerCircle;
      reset();
      lossPerCircleM = keepLoss;
      secondsPerCircle = keepPeriod;
      lastCourseDeg = courseDeg;
      circleStartAltM = altM;
      haveCourse = true;
      lastProgressMs = nowMs;
      circleStartMs = nowMs;
      return false;
    }

    if (fabsf(delta) < 0.5f) return false;

    const int8_t sign = delta > 0 ? 1 : -1;
    if (direction == 0) {
      direction = sign;
      accumulatedDeg = fabsf(delta);
      reversalDeg = 0;
      circleStartAltM = altM;
      lastProgressMs = nowMs;
      circleStartMs = nowMs;
      return false;
    }

    if (sign == direction) {
      accumulatedDeg += fabsf(delta);
      reversalDeg = 0;
      lastProgressMs = nowMs;
    } else {
      // Hysteresis: small wobbles against the turn direction do not end the circle.
      reversalDeg += fabsf(delta);
      if (reversalDeg > 30.0f) {
        // Reversing out of the turn ends the circling, for the same reason.
        const float keepLoss = lossPerCircleM;
        const float keepPeriod = secondsPerCircle;
        reset();
        lossPerCircleM = keepLoss;
        secondsPerCircle = keepPeriod;
        lastCourseDeg = courseDeg;
        circleStartAltM = altM;
        haveCourse = true;
        lastProgressMs = nowMs;
        circleStartMs = nowMs;
        return false;
      }
    }

    active = accumulatedDeg >= 200.0f || completedCircles > 0;

    if (accumulatedDeg >= 360.0f) {
      const float loss = circleStartAltM - altM;
      const float periodS = (nowMs - circleStartMs) * 0.001f;
      // Only believe a descending circle: a climbing one is a thermal, not a holding pattern.
      if (loss > 1.0f && loss < 60.0f) {
        lossPerCircleM = lossPerCircleM > 0 ? (lossPerCircleM * 0.5f + loss * 0.5f) : loss;
        if (periodS > 5.0f && periodS < 90.0f) {
          secondsPerCircle =
              secondsPerCircle > 0 ? (secondsPerCircle * 0.5f + periodS * 0.5f) : periodS;
        }
      }
      accumulatedDeg -= 360.0f;
      circleStartAltM = altM;
      circleStartMs = nowMs;
      if (completedCircles < 250) completedCircles++;
      return true;
    }
    return false;
  }

  // ============================ lifecycle ============================

  void LandingAssist::reset() {
    guidance_ = LandingGuidance();
    air_ = AirMass();
    circles_.reset();
    havePattern_ = false;
    patternLocked_ = false;
    haveCircleCount_ = false;
    lastCircleCount_ = 0;
    patternCommitS_ = 0;
    patternOffS_ = 0;
    directToTarget_ = false;
    reachedBaseTurn_ = false;
    patternSpec_ = CircuitSpec();
    patternLeft_ = true;
    patternFinalDir_ = Vec2{0, 1};
    patternEntryDir_ = Vec2{0, 1};
    state_ = AssistState::Off;
    disarmedByPilot_ = false;
    manualArm_ = false;
    countdownS_ = -1;
    commandBuffer_[0] = '\0';
    lastUpdateMs_ = 0;
    lastAltSampleMs_ = 0;
    altHistoryCount_ = 0;
    altHistoryNext_ = 0;
    armedAltM_ = 0;
    minAltSinceArmedM_ = 0;
    straightSeconds_ = 0;
    lastTrackRad_ = 0;
    haveLastTrack_ = false;
    turnRateRadPerS_ = 0;
    haveCircuitWind_ = false;
    circuitWindSpeedMps_ = 0;
    circuitWindFromRad_ = 0;
    windSettledSeconds_ = 0;
    havePlanAirspeed_ = false;
    planAirspeedMps_ = 0;
    haveTouchdown_ = false;
    smoothedTouchdownM_ = 0;
    haveHeldSpeed_ = false;
    heldSpeed_ = SpeedSetting::HandsUp;
    announcedArmed_ = false;
    announcedShort_ = false;
    announcedLong_ = false;
    announcedCircles_ = 0xFF;
    announcedEstablished_ = false;
    // Deliberately does NOT clear the plan selection: a pilot who marked the landing field
    // before walking up should still be pointed at it once the flight starts.
  }

  void LandingAssist::armManually() {
    disarmedByPilot_ = false;
    manualArm_ = true;
  }

  void LandingAssist::disarm() {
    manualArm_ = false;
    disarmedByPilot_ = true;
    state_ = AssistState::Off;
    guidance_ = LandingGuidance();
  }

  bool LandingAssist::isActive() const {
    return state_ != AssistState::Off && state_ != AssistState::Standby;
  }

  // ============================ history ============================

  void LandingAssist::pushAltitudeSample(float altM, uint32_t nowMs) {
    if (lastAltSampleMs_ != 0 && nowMs - lastAltSampleMs_ < 1000) return;
    lastAltSampleMs_ = nowMs;

    altHistoryM_[altHistoryNext_] = static_cast<int16_t>(altM);
    altHistoryNext_ = (altHistoryNext_ + 1) % ALT_HISTORY_S;
    if (altHistoryCount_ < ALT_HISTORY_S) altHistoryCount_++;
  }

  bool LandingAssist::altitudeChangeOver(float seconds, float& changeM) const {
    const uint8_t wanted = static_cast<uint8_t>(seconds);
    if (altHistoryCount_ < wanted || wanted == 0) return false;

    const uint8_t newestIndex = (altHistoryNext_ + ALT_HISTORY_S - 1) % ALT_HISTORY_S;
    const uint8_t oldestIndex = (altHistoryNext_ + ALT_HISTORY_S - wanted) % ALT_HISTORY_S;
    changeM = static_cast<float>(altHistoryM_[newestIndex] - altHistoryM_[oldestIndex]);
    return true;
  }

  // ============================ inputs ============================

  bool LandingAssist::readFix(double& lat, double& lon, float& trackRad,
                              float& groundSpeedMps) const {
    GPSPositionSnapshot fix;
    if (!gps.lastValidFix(fix) || !fix.valid) return false;
    lat = fix.latitude;
    lon = fix.longitude;
    trackRad = normalizeAngle(fix.courseDeg * RAD_PER_DEG);
    groundSpeedMps = fix.speedMps;
    return true;
  }

  float LandingAssist::planAirspeed() const {
    if (!havePlanAirspeed_) return airspeedFor(polar_, SpeedSetting::HandsUp);
    return clampf(planAirspeedMps_, GlidePolar::DEEP_BRAKE_MPS, GlidePolar::FULL_BAR_MPS);
  }

  float LandingAssist::bankFromTurnRateRad(float airspeedMps) const {
    // A coordinated turn at rate omega and speed v is banked at atan(v*omega/g).  Clamped well
    // short of vertical so a burst of GPS course noise cannot invent a 60 degree bank.
    const float bank = atanf(turnRateRadPerS_ * fmaxf(airspeedMps, 1.0f) / TurnModel::GRAVITY);
    return clampf(bank, 0.0f, 0.79f);  // 45 degrees
  }

  SpeedSetting LandingAssist::steadySpeed(const GlideEnvelope& envelope, float requiredGlide,
                                          SpeedSetting proposed) {
    const uint8_t proposedIndex = static_cast<uint8_t>(proposed);
    if (!haveHeldSpeed_) {
      heldSpeed_ = proposed;
      haveHeldSpeed_ = true;
      return heldSpeed_;
    }
    if (proposed == heldSpeed_) return heldSpeed_;

    const float heldGlide = envelope.groundGlide[static_cast<uint8_t>(heldSpeed_)];
    const float proposedGlide = envelope.groundGlide[proposedIndex];
    if (!(heldGlide > 0)) {  // the held setting is no longer available at all
      heldSpeed_ = proposed;
      return heldSpeed_;
    }
    if (!(proposedGlide > 0)) return heldSpeed_;

    const float heldError = fabsf(heldGlide - requiredGlide);
    const float proposedError = fabsf(proposedGlide - requiredGlide);
    if (heldError - proposedError > SPEED_CHANGE_MARGIN) heldSpeed_ = proposed;
    return heldSpeed_;
  }

  void LandingAssist::trackConditions(const WindEstimate& wind, float dtSeconds) {
    const float k = clampf(dtSeconds / WIND_TRACK_TAU_S, 0.0f, 1.0f);

    if (wind.validEstimate) {
      if (!haveCircuitWind_) {
        // Direction has no meaningful calm-air prior to blend from, so adopt it outright.  Speed
        // is ramped from zero, which is what keeps the circuit from jumping when the estimator
        // finally converges partway down the approach.
        circuitWindFromRad_ = wind.windDirectionFrom;
        haveCircuitWind_ = true;
      } else {
        circuitWindFromRad_ = normalizeAngle(
            circuitWindFromRad_ + k * wrapAngle(wind.windDirectionFrom - circuitWindFromRad_));
      }
      circuitWindSpeedMps_ += k * (wind.windSpeed - circuitWindSpeedMps_);
      windSettledSeconds_ += dtSeconds;

      if (wind.airspeedLive > 3.0f) {
        if (!havePlanAirspeed_) {
          planAirspeedMps_ = wind.airspeedLive;
          havePlanAirspeed_ = true;
        } else {
          planAirspeedMps_ += k * (wind.airspeedLive - planAirspeedMps_);
        }
      }
    }
  }

  void LandingAssist::updatePolarLearning(float dtSeconds, bool turning) {
    if (turning) return;
    if (!baro.climbRateAverageValid()) return;

    const WindEstimate& wind = windEstimator.getWindEstimate();
    if (!wind.validEstimate) return;

    const float airspeed = wind.airspeedLive;
    const float sink = -baro.climbRateAverage() * 0.01f;
    // Only fold in samples from air that looks close to neutral; otherwise we would be learning
    // the weather rather than the wing.
    if (fabsf(air_.wAirMps) > 0.3f) return;
    polar_.learn(airspeed, sink, dtSeconds);
  }

  // ============================ decisions ============================

  bool LandingAssist::evaluateCandidacy(float distanceM, float heightM, float entryHeightM) const {
    if (distanceM > CANDIDATE_RADIUS_M) return false;
    if (heightM <= HARD_FLOOR_M) return true;  // already committed
    if (entryHeightM <= 0) return heightM < 400.0f;
    return heightM < entryHeightM * CANDIDATE_HEIGHT_FACTOR;
  }

  bool LandingAssist::evaluateArming() const {
    if (manualArm_) return true;

    float descent = 0;
    if (!altitudeChangeOver(DESCENT_WINDOW_S, descent)) return false;
    if (descent > -ARM_DESCENT_M) return false;  // not coming down

    float climb = 0;
    if (altitudeChangeOver(CLIMB_WINDOW_S, climb) && climb > ARM_MAX_CLIMB_M) return false;
    return true;
  }

  void LandingAssist::updateTrackSteadiness(float trackRad, float groundSpeedMps, float dtSeconds) {
    // Below a walking pace the GPS course is mostly noise, so hold the accumulator rather than
    // letting jitter look like a turn.
    if (groundSpeedMps < 1.5f) return;

    if (!haveLastTrack_) {
      lastTrackRad_ = trackRad;
      haveLastTrack_ = true;
      straightSeconds_ = 0;
      turnRateRadPerS_ = 0;
      return;
    }

    const float turnedDeg = fabsf(wrapAngle(trackRad - lastTrackRad_)) * DEG_PER_RAD;
    lastTrackRad_ = trackRad;

    const float rateDegPerS = dtSeconds > 0 ? turnedDeg / dtSeconds : 0;

    // Smoothed, because the course field only moves when the receiver publishes a new fix: the
    // raw per-update rate alternates between zero and a spike at 5 Hz against a 1 Hz GPS.
    const float alpha = clampf(dtSeconds / 3.0f, 0.0f, 1.0f);
    turnRateRadPerS_ += alpha * (rateDegPerS * RAD_PER_DEG - turnRateRadPerS_);

    if (rateDegPerS <= ENTRY_MAX_TURN_RATE_DEG_S) {
      straightSeconds_ += dtSeconds;
    } else {
      straightSeconds_ = 0;
    }
  }

  void LandingAssist::update() {
    const uint32_t nowMs = millis();
    const float dtSeconds = lastUpdateMs_ == 0 ? 0.2f : (nowMs - lastUpdateMs_) * 0.001f;
    lastUpdateMs_ = nowMs;
    if (dtSeconds <= 0 || dtSeconds > 5.0f) return;

    heightReference.update(dtSeconds);

    LandingGuidance next;
    next.state = AssistState::Off;

    // --- inputs ---------------------------------------------------------------------------
    double lat = 0;
    double lon = 0;
    float trackRad = 0;
    float groundSpeedMps = 0;
    const bool haveFix = readFix(lat, lon, trackRad, groundSpeedMps);

    const WindEstimate& wind = windEstimator.getWindEstimate();
    if (haveFix) updateTrackSteadiness(trackRad, groundSpeedMps, dtSeconds);
    trackConditions(wind, dtSeconds);

    next.windValid = wind.validEstimate;
    next.circuitProvisional = !haveCircuitWind_ || windSettledSeconds_ < WIND_SETTLE_S;
    next.windSpeedMps = haveCircuitWind_ ? circuitWindSpeedMps_ : 0.0f;
    next.windFromRad = haveCircuitWind_ ? circuitWindFromRad_ : 0.0f;

    // Air mass: whatever the measured climb has left over once the wing's own sink is removed.
    if (baro.climbRateAverageValid()) {
      const float measuredClimb = baro.climbRateAverage() * 0.01f;
      const float liveAirspeed = planAirspeed();
      // A wing in a turn sinks faster at the same airspeed.  Charging that to the air would make
      // every holding circle look like it was flown in bad air -- which is precisely the case the
      // circle countdown exists to serve, and it would count the circles short.
      const float bank = bankFromTurnRateRad(liveAirspeed);
      const float expectedSink = polar_.sinkAt(liveAirspeed) / powf(cosf(bank), 1.5f);
      const float instantaneous = measuredClimb + expectedSink;
      const float alpha = clampf(dtSeconds / 20.0f, 0.0f, 1.0f);
      air_.wAirMps += alpha * (instantaneous - air_.wAirMps);
    }

    // --- circling detector ----------------------------------------------------------------
    if (haveFix && heightReference.valid() && groundSpeedMps > 1.0f) {
      circles_.update(trackRad * DEG_PER_RAD, heightReference.fusedAltM(), nowMs);
    }
    updatePolarLearning(dtSeconds, circles_.active);

    if (heightReference.valid()) pushAltitudeSample(heightReference.fusedAltM(), nowMs);

    // --- plan selection -------------------------------------------------------------------
    if (!haveFix || !heightReference.valid() || disarmedByPilot_) {
      if (!disarmedByPilot_) {
        const LandingPlan* waiting = landingPlans.selected();
        if (waiting == nullptr && landingPlans.planCount() > 0) {
          landingPlans.select(0);
          waiting = landingPlans.selected();
        }
        if (waiting != nullptr) {
          next.hasPlan = true;
          next.planName = waiting->name;
          next.state = AssistState::Standby;
        }
      }
      guidance_ = next;
      state_ = next.state;
      buildCommand(groundSpeedMps);
      return;
    }

    landingPlans.autoSelectForWind(next.windFromRad, lat, lon);
    const LandingPlan* plan = landingPlans.selected();
    if (!plan) {
      guidance_ = next;
      state_ = AssistState::Off;
      buildCommand(groundSpeedMps);
      return;
    }

    next.hasPlan = true;
    next.planName = plan->name;

    // --- geometry -------------------------------------------------------------------------
    const float trimAirspeed = planAirspeed();
    next.positionM = offsetFromLatLon(lat, lon, plan->lat, plan->lon);
    next.trackRad = trackRad;
    next.distanceToLzM = lengthOf(next.positionM);

    // The pattern is built around the glider, so it has to be built before anything is asked of
    // it.  A plan that fixes the approach or draws its own nodes overrides it inside buildCircuit.
    const Vec2 windVector =
        unitFromBearing(normalizeAngle(next.windFromRad + PI)) * next.windSpeedMps;
    const float entryLengthM = updatePattern(next.positionM, trackRad, windVector);
    if (!landingPlans.buildCircuit(patternFinalDir_, patternLeft_, patternSpec_, next.circuit,
                                   next.circuitSource)) {
      guidance_ = next;
      state_ = AssistState::Off;
      buildCommand(groundSpeedMps);
      return;
    }

    // Height above the landing point.  A reference captured while standing on the point is the
    // best case, because it shares its errors with the live estimate; otherwise fall back to
    // the point's elevation.
    const float referenceAltM = plan->hasReferenceAlt ? plan->referenceAltM : plan->elevationM;
    next.heightAboveLzM = heightReference.fusedAltM() - referenceAltM;

    // --- the one solution -------------------------------------------------------------------
    // There is no phase to pick a route for any more: the height needed to run in from here and
    // fly what is left of base and final is defined from wherever the glider happens to be, which
    // is exactly why it keeps working when the pilot ignores the drawn circuit.
    // Decided before the walk rather than after it, because the answer changes what the walk
    // costs: a glider on final pays the metres of final ahead of it, not a trip back out to the
    // base turn.
    // Have we been to the corner?  Not near the base leg somewhere along its length -- at the
    // turn onto it.  Everything that shortens the planned route hangs off this one latch, and it
    // only ever gets set by actually going there.
    if (lengthOf(next.circuit.baseEntry - next.positionM) <= BASE_REACHED_M) {
      reachedBaseTurn_ = true;
    }

    PathLeg leg = classifyLeg(next.positionM, trackRad, next.circuit, reachedBaseTurn_);
    ApproachSolution solution =
        solveApproach(next.positionM, next.circuit, trimAirspeed, windVector, polar_, air_, turns_,
                      leg == PathLeg::Final);

    // Is the circuit still the plan?  Both plans are costed from here and the one that lands
    // nearer the target wins.  Nothing is overwritten until that is decided, so the comparison is
    // always circuit against line rather than line against itself.
    const Circuit straightCircuit = directCircuit(next.positionM);
    ApproachSolution straightSolution;
    if (reachedBaseTurn_) {
      straightSolution = solveApproach(next.positionM, straightCircuit, trimAirspeed, windVector,
                                       polar_, air_, turns_, true);

      // Below this the smallest drawable pattern no longer fits around the field: there is
      // nothing left to compare, and the glider is landing.
      const bool tooClose = next.distanceToLzM < MIN_PATTERN_LEG_M * DIRECT_RANGE_FACTOR;

      bool landsNearer = false;
      bool offAxisOnFinal = false;
      if (solution.valid && straightSolution.valid) {
        // The line has to land in roughly the direction the circuit meant to.  Otherwise it is a
        // different landing dressed up as a shortcut to the same one.
        const float alignmentRad = fabsf(
            wrapAngle(bearingOf(straightCircuit.finalDir) - bearingOf(next.circuit.finalDir)));
        if (alignmentRad <= DIRECT_ALIGNMENT_RAD) {
          offAxisOnFinal =
              leg == PathLeg::Final && solution.distanceToFinalM > DIRECT_OFF_AXIS_M;
          const auto missCost = [](float errorM) {
            return errorM >= 0 ? errorM : -errorM * SHORT_MISS_WEIGHT;
          };
          const float circuitMissM = missCost(touchdownErrorM(next.heightAboveLzM, solution));
          const float straightMissM =
              missCost(touchdownErrorM(next.heightAboveLzM, straightSolution));
          const float marginM = directToTarget_ ? -DIRECT_BETTER_BY_M : DIRECT_BETTER_BY_M;
          landsNearer = straightMissM + marginM < circuitMissM;
        }
      }

      // Once the line has been taken on final, it is kept.  Going back to the circuit from there
      // means redrawing a dogleg across the approach with tens of metres to run, and the picture
      // flickering between two plans at fifteen metres is worse than either of them.
      const bool holdOnFinal = directToTarget_ && leg == PathLeg::Final;
      directToTarget_ = tooClose || landsNearer || offAxisOnFinal || holdOnFinal;
    } else {
      directToTarget_ = false;
    }

    if (directToTarget_ && next.distanceToLzM > 2.0f && straightSolution.valid) {
      next.circuit = straightCircuit;
      leg = PathLeg::Final;
      solution = straightSolution;
    }
    next.directToTarget = directToTarget_;

    // --- state machine --------------------------------------------------------------------
    const bool candidate = evaluateCandidacy(next.distanceToLzM, next.heightAboveLzM,
                                             solution.valid ? solution.heightRequiredM : 0.0f);

    AssistState state = state_;
    if (state == AssistState::Off || state == AssistState::Standby) {
      state = candidate && evaluateArming() ? AssistState::Armed : AssistState::Standby;
      if (state == AssistState::Armed) {
        armedAltM_ = heightReference.fusedAltM();
        minAltSinceArmedM_ = armedAltM_;
      }
    } else {
      // Once armed, a sustained climb means this is a low save rather than an approach.
      const float altM = heightReference.fusedAltM();
      if (altM < minAltSinceArmedM_) minAltSinceArmedM_ = altM;

      if (state == AssistState::Suspended) {
        if (altM < minAltSinceArmedM_ + SUSPEND_CLIMB_M * 0.5f && evaluateArming()) {
          state = AssistState::Armed;
        }
      } else if (altM > minAltSinceArmedM_ + SUSPEND_CLIMB_M) {
        state = AssistState::Suspended;
      } else if (!candidate && next.distanceToLzM > CANDIDATE_RADIUS_M) {
        state = AssistState::Standby;
      }
    }

    if (solution.valid && state != AssistState::Standby && state != AssistState::Off) {
      next.leg = leg;
      next.established = leg == PathLeg::Final;

      if (state == AssistState::Armed || state == AssistState::Base ||
          state == AssistState::Final) {
        state = leg == PathLeg::Final  ? AssistState::Final
                : leg == PathLeg::Base ? AssistState::Base
                                       : AssistState::Armed;
      }
    }

    // --- committing to the pattern ----------------------------------------------------------
    // How far the glider is from the plan it is being shown, which is not the same as how far it
    // is from the join point.  Before the base turn the plan is the entry line, so the deviation
    // is the cross-track distance from it; after the base turn it is the leg being flown.  The
    // length of the entry leg is not a deviation at all -- it is a leg, and one the pilot means
    // to fly.  Treating it as error put 75 m of band on the touchdown figure from 300 m out and
    // suppressed the number for the whole approach.
    {
      const Vec2 entryDir = next.circuit.downwindDir();
      const Vec2 fromBaseTurn = next.positionM - next.circuit.baseEntry;
      if (dot(fromBaseTurn, entryDir) < 0) {
        next.deviationM = fabsf(dot(fromBaseTurn, perpLeft(entryDir)));
      } else {
        next.deviationM = fminf(solution.distanceToBaseM, solution.distanceToFinalM);
      }
    }

    // The pattern has to stop moving, and early, or nothing it produces can converge: rebuilt
    // every update it puts the glider at the start of its own entry leg by construction, which is
    // permanently "if you join", permanently no leg, and a required height that stops falling as
    // the field gets closer.
    //
    // Three things commit it.  Flying the drawn entry leg to its end is the tidy case and almost
    // never the real one -- solved fresh from out in the circuit the entry leg is never shorter
    // than the final leg, so that test alone waits forever.  Flying straight for a few seconds
    // inside the field's neighbourhood is the ordinary case: a pilot on a hold is turning, a
    // pilot starting an approach is not, and the turn rate says which without going through the
    // circle detector, whose "still circling" latches for the rest of the flight.  And running
    // out of surplus commits it whatever else is true, because that is the approach starting.
    const float surplusNowM = next.heightAboveLzM - solution.heightRequiredM;
    const bool flyingStraight = fabsf(turnRateRadPerS_) < PATTERN_COMMIT_TURN_RATE;
    if (solution.valid && flyingStraight && next.distanceToLzM < PATTERN_COMMIT_RANGE_M) {
      patternCommitS_ += dtSeconds;
    } else {
      patternCommitS_ = 0;
    }

    if (!patternLocked_ && solution.valid && state != AssistState::Standby &&
        state != AssistState::Off) {
      if (entryLengthM < PATTERN_LOCK_ENTRY_M || patternCommitS_ >= PATTERN_COMMIT_S ||
          surplusNowM <= 0) {
        patternLocked_ = true;
      }
    }

    // Given up only after a sustained departure from it.  One wide turn is not a change of plan,
    // and re-planning is the expensive thing here: it makes every reading conditional again.
    if (patternLocked_ && next.deviationM > PATTERN_ABANDON_M && next.leg == PathLeg::Entry) {
      patternOffS_ += dtSeconds;
      if (patternOffS_ >= PATTERN_ABANDON_S) patternLocked_ = false;
    } else {
      patternOffS_ = 0;
    }

    if (state == AssistState::Standby || state == AssistState::Off) {
      patternLocked_ = false;
      havePattern_ = false;
      patternCommitS_ = 0;
      directToTarget_ = false;
      reachedBaseTurn_ = false;
    }
    // Going direct is a decision too, and a firmer one than committing to a circuit: nothing
    // about the straight line is conditional on joining anything.
    next.patternCommitted = patternLocked_ || directToTarget_;

    // The hard floor wins over everything.
    if (state != AssistState::Off && state != AssistState::Standby &&
        next.heightAboveLzM < HARD_FLOOR_M) {
      state = AssistState::Flare;
    }

    next.state = state;
    next.manoeuvreCuesAllowed = next.heightAboveLzM >= MANOEUVRE_FLOOR_M;
    next.advisoryAllowed = state != AssistState::Flare;

    // --- what it means ----------------------------------------------------------------------
    if (next.advisoryAllowed && state != AssistState::Standby && state != AssistState::Off &&
        solution.valid) {
      next.solutionValid = true;
      next.heightRequiredM = solution.heightRequiredM;
      next.surplusM = next.heightAboveLzM - solution.heightRequiredM;
      next.touchdownErrorM = next.surplusM * solution.finalGroundGlide;

      // Touchdown uncertainty is height uncertainty multiplied by the glide ratio, which is why
      // the display works in tens of metres and never in single ones.  Departure from the drawn
      // plan adds to it, because a pilot 100 m off the line will not fly the geometry the walk
      // costed -- but only departure does.  The entry leg itself is a leg, not an error.
      const float heightSigma = heightReference.uncertaintyAtM(next.heightAboveLzM);
      const float band =
          heightSigma * solution.finalGroundGlide + OFF_PATH_BAND_FACTOR * next.deviationM;
      next.touchdownBandM = fmaxf(MIN_REPORTABLE_ERROR_M, band);

      // Without a wind estimate the approach direction is a guess, and so is everything measured
      // against it.  The size test on the projection is only there for the uncommitted case: a
      // pattern still being redrawn under the glider can throw a figure of hundreds of metres
      // that says nothing about where it will land.  Once the plan is fixed, a large number is
      // the answer -- "you cannot make this pattern" is exactly what the pilot needs -- and
      // withholding it was the assistant showing "--" all the way to the ground.
      next.touchdownUsable =
          !next.circuitProvisional && next.touchdownBandM <= MAX_USEFUL_BAND_M &&
          (next.patternCommitted ||
           fabsf(next.touchdownErrorM) <= MAX_USEFUL_BANDS * next.touchdownBandM);
      next.onTarget = next.touchdownUsable && fabsf(next.touchdownErrorM) <= next.touchdownBandM;

      // --- speed guidance ------------------------------------------------------------------
      if (next.established && next.heightAboveLzM > 0.5f) {
        const GlideEnvelope envelope =
            solveEnvelope(next.circuit.finalDir, windVector, polar_, air_);
        if (envelope.valid) {
          const float required = solution.finalDistanceM / next.heightAboveLzM;
          next.speedValid = true;
          next.speed = steadySpeed(envelope, required, bestSettingFor(envelope, required));
          next.unreachable = required > envelope.maxGroundGlide;
          next.aboveEnvelope = required < envelope.minGroundGlide;
        }
      }
    }

    // --- circle countdown -------------------------------------------------------------------
    next.circling = circles_.active;
    next.lossPerCircleM = circles_.lossPerCircleM;
    if (!next.circling) haveCircleCount_ = false;
    if (next.circling && next.solutionValid && circles_.lossPerCircleM > 1.0f &&
        (state == AssistState::Armed || state == AssistState::Suspended)) {
      // What one more circle really costs.  A circle in wind is a translation as well as a
      // descent: holding upwind of the approach the drift carries you toward it and each circle
      // is cheaper than its height loss; holding downwind of it, every circle both drops you and
      // pushes you further away, and counting only the height loss would flatter the answer in
      // exactly the case where being wrong is dangerous.  Re-solving from the drifted position
      // prices both directions with the same machinery.
      float costPerCircle = circles_.lossPerCircleM;
      if (circles_.secondsPerCircle > 0) {
        const Vec2 drifted = next.positionM + windVector * circles_.secondsPerCircle;
        const ApproachSolution afterOne = solveApproach(
            drifted, next.circuit, trimAirspeed, windVector, polar_, air_, turns_,
            leg == PathLeg::Final);
        if (afterOne.valid) costPerCircle += afterOne.heightRequiredM - solution.heightRequiredM;
      }
      // A circle can never be free, however favourable the drift.
      costPerCircle = fmaxf(costPerCircle, circles_.lossPerCircleM * 0.25f);

      // Always round down.  Leaving high is a manageable problem; leaving low is not.
      const float raw = next.surplusM / costPerCircle;
      uint8_t count = raw <= 0 ? 0 : static_cast<uint8_t>(fminf(floorf(raw), 9.0f));

      // Hold the previous count while the raw figure is only just over the boundary.  A holding
      // circle moves the glider forty metres and back, which moves the entry leg and therefore
      // the surplus by a little under half a circle's worth -- enough to flip a count sitting on
      // an integer twice a turn, which reads as the assistant changing its mind.
      if (haveCircleCount_ && count != lastCircleCount_ && raw > 0) {
        const float toPrevious = raw - static_cast<float>(lastCircleCount_);
        if (toPrevious > -CIRCLE_COUNT_HYSTERESIS && toPrevious < 1.0f + CIRCLE_COUNT_HYSTERESIS) {
          count = lastCircleCount_;
        }
      }
      lastCircleCount_ = count;
      haveCircleCount_ = true;
      next.circlesRemaining = count;

      // While there are circles still to fly, the count is the readout and a touchdown distance
      // is not: the leave-now figure is hundreds of metres by definition, since that surplus is
      // the whole reason to be circling.
      if (next.circlesRemaining > 0) {
        next.touchdownUsable = false;
        next.onTarget = false;
      }
    }

    next.joinPointM = solution.joinPoint;
    next.joinOnBase = solution.joinOnBase;
    const Vec2 toJoin = solution.joinPoint - next.positionM;
    next.exitBearingRad = bearingOf(toJoin);

    // --- output smoothing -------------------------------------------------------------------
    // Rebuilt five times a second from a live position and a live wind, so the raw figure jitters.
    // Only ever applied to a figure being shown; a suppressed one is dropped so the filter cannot
    // carry a stale answer into the next time the number appears.
    if (next.touchdownUsable) {
      if (!haveTouchdown_) {
        smoothedTouchdownM_ = next.touchdownErrorM;
        haveTouchdown_ = true;
      } else {
        const float k = clampf(dtSeconds / TOUCHDOWN_TAU_S, 0.0f, 1.0f);
        smoothedTouchdownM_ += k * (next.touchdownErrorM - smoothedTouchdownM_);
      }
      next.touchdownErrorM = smoothedTouchdownM_;
      next.onTarget = fabsf(next.touchdownErrorM) <= next.touchdownBandM;
    } else {
      haveTouchdown_ = false;
    }

    guidance_ = next;
    state_ = state;

    buildCommand(groundSpeedMps);
    playCueSounds();
  }



  float LandingAssist::updatePattern(const Vec2& positionM, float trackRad,
                                     const Vec2& windVectorMps) {
    if (patternLocked_) {
      // Locked: report what is left of the entry leg for the caller's benefit, but change
      // nothing -- the leg lengths included.  A pattern whose legs went on resizing after it was
      // committed would be a pattern that still moves, which is the thing commitment exists to
      // stop.
      const Circuit held = generateCircuit(patternFinalDir_, patternLeft_, patternSpec_);
      return lengthOf(held.baseEntry - positionM);
    }

    // Full-size legs while there is room for them.  Closer in than about one and a half base legs
    // there is not: the entry leg cannot start ahead of the glider, and the construction answers
    // with a right angle flown across the field.  Legs of range/sqrt(2) are the largest that fit
    // with the base turn exactly underneath, so the pattern shrinks to what will actually go in
    // the space left rather than degenerating.
    CircuitSpec spec;
    const float rangeM = lengthOf(positionM);
    const float fitM = clampf(rangeM * PATTERN_FIT_FACTOR, MIN_PATTERN_LEG_M, spec.baseM);
    spec.baseM = fitM;
    spec.finalM = fitM;
    patternSpec_ = spec;

    // Re-planning invalidates having reached the old base turn: it is somewhere else now.
    reachedBaseTurn_ = false;

    // The direction to steer the construction by: the entry leg already being flown, or the
    // glider's ground track the first time round.  Without it the two solutions of the geometry
    // are equally good answers and the pattern would flip between them.
    const Vec2 reference = havePattern_ ? patternEntryDir_ : unitFromBearing(trackRad);

    Vec2 leftDir, rightDir;
    float leftEntryM = 0, rightEntryM = 0;
    const bool haveLeft =
        patternApproachDir(positionM, true, spec, reference, leftDir, leftEntryM);
    const bool haveRight =
        patternApproachDir(positionM, false, spec, reference, rightDir, rightEntryM);
    if (!haveLeft && !haveRight) return 0;

    // Which way round.  Both patterns land on the same point, so two things separate them: how
    // much turning it takes to get onto the entry leg, and which way the final leg ends up
    // pointing into the wind.
    //
    // Turning decides only when one side is clearly easier -- a whole radian clearly.  Ground
    // track is noisy, it sweeps through everything while circling, and near the field the two
    // entry directions are close together, so leaving the choice to it is what made the picture
    // flip sides.  When neither side is clearly easier, the landing direction decides, and that
    // one holds still: the wind estimate moves over tens of seconds, not tenths.
    bool wantLeft = patternLeft_;
    if (haveLeft && haveRight) {
      const float leftTurnRad = fabsf(wrapAngle(bearingOf(leftDir * -1.0f) - trackRad));
      const float rightTurnRad = fabsf(wrapAngle(bearingOf(rightDir * -1.0f) - trackRad));

      // Headwind on the final leg of each candidate: the wind blows along windVectorMps, so the
      // component against the direction of travel is what is left to land into.
      const float leftHeadwindMps = -dot(windVectorMps, leftDir);
      const float rightHeadwindMps = -dot(windVectorMps, rightDir);

      const bool turnDecides =
          !circles_.active && fabsf(leftTurnRad - rightTurnRad) > SIDE_SWITCH_MARGIN_RAD;
      const bool windDecides =
          fabsf(leftHeadwindMps - rightHeadwindMps) > SIDE_WIND_MARGIN_MPS;

      if (turnDecides) {
        wantLeft = leftTurnRad < rightTurnRad;
      } else if (windDecides) {
        wantLeft = leftHeadwindMps > rightHeadwindMps;
      } else if (!havePattern_) {
        // Nothing to go on and nothing to keep: take the side that needs less turning now.
        wantLeft = leftTurnRad <= rightTurnRad;
      }
    } else {
      wantLeft = haveLeft;
    }

    patternLeft_ = wantLeft;
    patternFinalDir_ = wantLeft ? leftDir : rightDir;
    patternEntryDir_ = patternFinalDir_ * -1.0f;
    havePattern_ = true;
    return wantLeft ? leftEntryM : rightEntryM;
  }

  Circuit LandingAssist::directCircuit(const Vec2& positionM) const {
    // A one-leg pattern.  The solver needs no special case for it: with a zero-length base leg
    // the glider projects onto its own final leg at full length, so it pays the straight line and
    // nothing else, and the page draws one dashed line because that is all there is.
    Circuit direct;
    const Vec2 toTarget = Vec2{0, 0} - positionM;
    const float rangeM = lengthOf(toTarget);
    direct.leftCircuit = patternLeft_;
    direct.finalDir = rangeM > 1.0f ? toTarget * (1.0f / rangeM) : patternFinalDir_;
    direct.finalEntry = direct.finalDir * -rangeM;
    direct.baseEntry = direct.finalEntry;
    return direct;
  }

  PathLeg LandingAssist::classifyLeg(const Vec2& positionM, float trackRad, const Circuit& circuit,
                                     bool afterBaseTurn) const {
    const Vec2 finalDir = circuit.finalDir;
    const Vec2 baseDir = circuit.baseDir();
    const float finalLengthM = circuit.finalLengthM();

    const float alongFinalM = -dot(positionM, finalDir);
    const float crossFinalM = fabsf(dot(positionM, perpLeft(finalDir)));
    const float finalTrackError = fabsf(wrapAngle(trackRad - bearingOf(finalDir)));

    // Established on the final leg: on it, in it, and pointing down it.  True at any time,
    // because a glider in that state is landing off that leg whatever it did beforehand.
    if (alongFinalM > -5.0f && alongFinalM <= finalLengthM + 5.0f &&
        crossFinalM <= ESTABLISHED_CORRIDOR_M && finalTrackError <= ESTABLISHED_TRACK_RAD) {
      return PathLeg::Final;
    }

    // The generous version waits for the base turn.  Calling a glider "on final" from 90 m off
    // the axis has the same effect as flying direct -- the walk stops costing the circuit and the
    // picture stops drawing it -- and that is not a decision to make while the circuit is still
    // ahead.  There is deliberately no "close enough and pointing at it" shortcut here: whether
    // the straight line beats the circuit is decided by comparing where each one lands, not by
    // where the nose happens to be pointing.
    if (afterBaseTurn) {
      if (alongFinalM > -LEG_OVERSHOOT_M && alongFinalM <= finalLengthM + LEG_OVERSHOOT_M &&
          crossFinalM <= LEG_CORRIDOR_M && finalTrackError <= LEG_TRACK_TOLERANCE_RAD) {
        return PathLeg::Final;
      }

    }

    // On the base leg, by the same two tests against that leg.
    const Vec2 fromBaseTurn = positionM - circuit.baseEntry;
    const float alongBaseM = dot(fromBaseTurn, baseDir);
    const float crossBaseM = fabsf(dot(fromBaseTurn, perpLeft(baseDir)));
    const float baseTrackError = fabsf(wrapAngle(trackRad - bearingOf(baseDir)));
    if (alongBaseM > -LEG_OVERSHOOT_M && alongBaseM <= circuit.baseLengthM() + LEG_OVERSHOOT_M &&
        crossBaseM <= LEG_CORRIDOR_M && baseTrackError <= LEG_TRACK_TOLERANCE_RAD) {
      return PathLeg::Base;
    }

    return PathLeg::Entry;
  }

  void LandingAssist::buildCommand(float groundSpeedMps) {
    (void)groundSpeedMps;
    countdownS_ = -1;
    Command command = Command::None;

    switch (guidance_.state) {
      case AssistState::Off:
        command = Command::None;
        break;
      case AssistState::Standby:
        command = Command::Standby;
        break;
      case AssistState::Flare:
        command = Command::Flare;
        break;

      case AssistState::Suspended:
      case AssistState::Base:
      case AssistState::Armed:
        if (guidance_.circling && guidance_.lossPerCircleM > 1.0f &&
            guidance_.manoeuvreCuesAllowed) {
          // Circle cues are manoeuvre cues, and they stop where the other manoeuvre cues stop.
          // The detector goes on reporting "circling" for the rest of the flight once it has seen
          // one turn, so without this a glider at fifteen metres on short final was still being
          // told GO NOW -- an instruction to leave a circle it stopped flying two minutes ago.
          command = guidance_.circlesRemaining == 0   ? Command::GoNow
                    : guidance_.circlesRemaining == 1 ? Command::LastCircle
                                                      : Command::Circles;
        } else if (guidance_.touchdownUsable &&
                   guidance_.touchdownErrorM < -guidance_.touchdownBandM) {
          // Not enough height to reach the gate.  Never a speed cue here: pulling brake to stretch
          // a glide toward a field you cannot reach is the classic fatal mistake, so the assistant
          // says only that it is short and leaves the choice of somewhere else to the pilot.
          command = Command::Short;
        } else if (guidance_.touchdownUsable &&
                   guidance_.touchdownErrorM <= guidance_.touchdownBandM) {
          // The surplus is inside the noise: there is nothing left to spend, so go.  Compared in
          // touchdown metres rather than height metres because that is what the band is measured
          // in -- the two differ by the glide ratio, and mixing them made a glider with 130 m in
          // hand read GO NOW.
          command = Command::GoNow;
        } else {
          command = Command::Armed;
        }
        break;

      case AssistState::Final:
        if (guidance_.unreachable) {
          command = Command::Short;
        } else if (guidance_.speedValid) {
          command = Command::Speed;
        } else {
          command = Command::Armed;
        }
        break;
    }

    guidance_.command = command;
  }

  const char* LandingAssist::commandText() const {
    switch (guidance_.command) {
      case Command::Standby:
        return "STANDBY";
      case Command::Armed:
        return "ARMED";
      case Command::Circles: {
        static char buffer[10];
        snprintf(buffer, sizeof(buffer), "%u MORE", guidance_.circlesRemaining);
        return buffer;
      }
      case Command::LastCircle:
        return "LAST";
      case Command::GoNow:
        return "GO NOW";
      case Command::Short:
        return "SHORT";
      case Command::Flare:
        return "LAND";
      case Command::Speed:
        switch (guidance_.speed) {
          case SpeedSetting::FullBrake:
            return "BRAKE++";
          case SpeedSetting::Brake:
            return "BRAKE";
          case SpeedSetting::HandsUp:
            return "HANDS UP";
          case SpeedSetting::Bar:
            return "BAR";
          case SpeedSetting::FullBar:
          default:
            return "BAR++";
        }
      case Command::None:
      default:
        return "";
    }
  }

  const char* LandingAssist::stateText() const {
    switch (guidance_.state) {
      case AssistState::Standby:
        return "STANDBY";
      case AssistState::Armed:
        return guidance_.directToTarget ? "DIRECT"
               : guidance_.circling     ? "CIRCLING"
               : guidance_.patternCommitted ? "ENTRY"
                                            : "ARMED";
      case AssistState::Base:
        return "BASE";
      case AssistState::Suspended:
        return "CLIMBING";
      case AssistState::Final:
        return guidance_.directToTarget ? "DIRECT" : "FINAL";
      case AssistState::Flare:
        return "LANDING";
      case AssistState::Off:
      default:
        return "OFF";
    }
  }

  void LandingAssist::playCueSounds() {
    // Silence is the default state.  A vario chirping through a landing circuit is noise the
    // pilot learns to ignore, and then they also ignore the cue that mattered.
    if (guidance_.state == AssistState::Off || guidance_.state == AssistState::Standby) {
      announcedArmed_ = false;
        announcedShort_ = false;
      announcedLong_ = false;
      announcedCircles_ = 0xFF;
      return;
    }
    if (guidance_.state == AssistState::Flare) return;

    if (!announcedArmed_) {
      announcedArmed_ = true;
      speaker.playSound(fx::doubleClick);
    }

    // One cue when the glider settles onto the approach.
    if (guidance_.established != announcedEstablished_) {
      announcedEstablished_ = guidance_.established;
      if (guidance_.established) speaker.playSound(fx::doubleRise);
    }

    // Circle countdown clicks, so the count needs no glance at all.
    if (guidance_.circling && guidance_.circlesRemaining != announcedCircles_) {
      announcedCircles_ = guidance_.circlesRemaining;
      if (guidance_.circlesRemaining == 0) {
        speaker.playSound(fx::tripleRise);
      } else {
        speaker.playSound(fx::click);
      }
    }

    if (!guidance_.solutionValid || !guidance_.touchdownUsable) return;

    if (!announcedShort_ && guidance_.touchdownErrorM < -SHORT_ALERT_M) {
      announcedShort_ = true;
      speaker.playSound(fx::decrease);
    } else if (guidance_.touchdownErrorM > -SHORT_ALERT_M * 0.5f) {
      announcedShort_ = false;
    }

    if (!announcedLong_ && guidance_.touchdownErrorM > LONG_ALERT_M &&
        guidance_.manoeuvreCuesAllowed) {
      announcedLong_ = true;
      speaker.playSound(fx::tripleRise);
    } else if (guidance_.touchdownErrorM < LONG_ALERT_M * 0.5f) {
      announcedLong_ = false;
    }
  }

}  // namespace landing
