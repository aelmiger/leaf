#include "tests/approach_solver_tests.h"

#include <Arduino.h>
#include <math.h>

#include "navigation/approach_solver.h"

namespace {
  using namespace landing;

  uint16_t failures = 0;

  void expect(bool condition, const char* what) {
    if (condition) return;
    failures++;
    Serial.print("  FAIL: ");
    Serial.println(what);
  }

  void expectNear(float actual, float expected, float tolerance, const char* what) {
    if (fabsf(actual - expected) <= tolerance) return;
    failures++;
    Serial.print("  FAIL: ");
    Serial.print(what);
    Serial.print(" (got ");
    Serial.print(actual, 3);
    Serial.print(", expected ");
    Serial.print(expected, 3);
    Serial.println(")");
  }

  // The seeded polar should pass through the anchor points it was fitted to.
  void testPolarShape() {
    GlidePolar polar;
    expectNear(polar.sinkAt(7.0f), 1.50f, 0.02f, "polar at deep brake");
    expectNear(polar.sinkAt(8.5f), 1.00f, 0.01f, "polar at min sink");
    expectNear(polar.sinkAt(10.0f), 1.10f, 0.02f, "polar at trim");
    expectNear(polar.sinkAt(12.0f), 1.40f, 0.02f, "polar at 12 m/s");
    expectNear(polar.sinkAt(14.0f), 1.90f, 0.02f, "polar at full bar");

    // Minimum sink must actually be the minimum.
    expect(polar.sinkAt(8.5f) < polar.sinkAt(8.0f), "min sink is a minimum (slow side)");
    expect(polar.sinkAt(8.5f) < polar.sinkAt(9.0f), "min sink is a minimum (fast side)");
  }

  // Learning shifts the curve without changing its shape, and is bounded.
  void testPolarLearning() {
    GlidePolar polar;
    const float shapeBefore = polar.sinkAt(12.0f) - polar.sinkAt(8.5f);
    for (uint16_t i = 0; i < 400; i++) polar.learn(10.0f, 1.40f, 1.0f);
    const float shapeAfter = polar.sinkAt(12.0f) - polar.sinkAt(8.5f);

    expect(polar.sinkAt(10.0f) > 1.25f, "learning follows a sinkier wing");
    expectNear(shapeAfter, shapeBefore, 0.01f, "learning preserves the curve shape");

    // Absurd samples must not move the estimate at all.
    GlidePolar guarded;
    const float before = guarded.minSinkMps;
    guarded.learn(10.0f, 40.0f, 1.0f);
    guarded.learn(999.0f, 1.1f, 1.0f);
    expectNear(guarded.minSinkMps, before, 0.0001f, "implausible samples are rejected");
  }

  // Lift is discounted and decays; sink is believed in full.  This asymmetry is the single most
  // safety-relevant decision in the feature, so it gets its own test.
  void testAirMassAsymmetry() {
    AirMass sinking;
    sinking.wAirMps = -1.0f;
    expectNear(sinking.expectedOver(10.0f), -1.0f, 0.001f, "sink counted in full");
    expectNear(sinking.expectedOver(120.0f), -1.0f, 0.001f, "sink does not decay");

    AirMass rising;
    rising.wAirMps = 1.0f;
    expect(rising.expectedOver(10.0f) < 0.5f, "lift is discounted immediately");
    expect(rising.expectedOver(90.0f) < rising.expectedOver(10.0f), "lift decays with time");
    expect(rising.expectedOver(600.0f) < 0.05f, "lift washes out over a long leg");

    AirMass boomer;
    boomer.wAirMps = 12.0f;
    expect(boomer.expectedOver(1.0f) <= AirMass::CLAMP_MPS, "lift is clamped");
  }

  // Left-hand circuit: base perpendicular to final, both legs the length the spec asks for, and
  // the landing point on the pilot's left while running down the entry leg.
  void testCircuitGeometry() {
    const Vec2 north{0, 1};
    CircuitSpec spec;
    const Circuit circuit = generateCircuit(north, true, spec);

    expectNear(dot(circuit.finalDir, circuit.baseDir()), 0.0f, 0.001f, "base is perpendicular");
    expectNear(dot(circuit.finalDir, circuit.downwindDir()), -1.0f, 0.001f,
               "downwind opposes final");

    expectNear(circuit.finalLengthM(), spec.finalM, 0.01f, "final leg is the length asked for");
    expectNear(circuit.baseLengthM(), spec.baseM, 0.01f, "base leg is the length asked for");

    // Final entry sits behind the landing point along the approach.
    expect(dot(circuit.finalEntry, circuit.finalDir) < 0, "final entry is behind the target");

    // Landing point (the origin) must lie to the pilot's left on the entry leg.
    const Vec2 pilotsLeft = perpLeft(circuit.downwindDir());
    const Vec2 toTarget = Vec2{0, 0} - circuit.baseEntry;
    expect(dot(pilotsLeft, toTarget) > 0, "left circuit keeps the LZ on the left");

    // And the mirror image for a right-hand circuit.
    const Circuit rightCircuit = generateCircuit(north, false, spec);
    const Vec2 rightPilotsLeft = perpLeft(rightCircuit.downwindDir());
    const Vec2 rightToTarget = Vec2{0, 0} - rightCircuit.baseEntry;
    expect(dot(rightPilotsLeft, rightToTarget) < 0, "right circuit keeps the LZ on the right");
  }

  void testWindTriangle() {
    GlidePolar polar;
    AirMass still;
    const Vec2 north{0, 1};

    // Into a 4 m/s headwind at 10 m/s airspeed we make good 6 m/s.
    const LegSolution head = solveLeg(north, 600.0f, 10.0f, Vec2{0, -4}, polar, still);
    expect(head.reachable, "headwind leg is reachable");
    expectNear(head.groundSpeedMps, 6.0f, 0.01f, "headwind ground speed");
    expectNear(head.timeS, 100.0f, 0.5f, "headwind leg time");

    // Downwind we make good 14 m/s.
    const LegSolution tail = solveLeg(north, 600.0f, 10.0f, Vec2{0, 4}, polar, still);
    expectNear(tail.groundSpeedMps, 14.0f, 0.01f, "tailwind ground speed");

    // Pure crosswind: ground speed is sqrt(v^2 - w^2).
    const LegSolution cross = solveLeg(north, 600.0f, 10.0f, Vec2{6, 0}, polar, still);
    expectNear(cross.groundSpeedMps, 8.0f, 0.01f, "crosswind ground speed");

    // A crosswind stronger than our airspeed means the track cannot be held at all.
    const LegSolution impossible = solveLeg(north, 600.0f, 8.0f, Vec2{12, 0}, polar, still);
    expect(!impossible.reachable, "unholdable track is reported unreachable");
  }

  // The pattern is built from the glider's own position: a straight entry leg, 90 degrees onto a
  // base leg of the spec length, 90 degrees again onto a final leg of the spec length, landing on
  // the target.  Everything below is that sentence written as arithmetic.
  void testPatternFromPosition() {
    CircuitSpec spec;
    const Vec2 pos{-600.0f, -450.0f};  // south-west of the field, 750 m out
    const Vec2 track{0.8f, 0.6f};      // heading roughly at it

    Vec2 finalDir;
    float entryM = 0;
    expect(patternApproachDir(pos, true, spec, track, finalDir, entryM),
           "a pattern exists from 750 m out");
    expect(entryM > 0, "the entry leg has length");

    const Circuit circuit = generateCircuit(finalDir, true, spec);
    const Vec2 entryDir = finalDir * -1.0f;

    // The entry leg starts at the glider and ends at the base turn.
    const Vec2 baseTurn = pos + entryDir * entryM;
    expectNear(lengthOf(baseTurn - circuit.baseEntry), 0.0f, 0.5f,
               "the entry leg ends on the base turn");

    // Two right angles, two fixed lengths.
    expectNear(dot(entryDir, circuit.baseDir()), 0.0f, 0.001f, "entry to base is a right angle");
    expectNear(dot(circuit.baseDir(), finalDir), 0.0f, 0.001f, "base to final is a right angle");
    expectNear(circuit.baseLengthM(), spec.baseM, 0.5f, "the base leg is the length asked for");
    expectNear(circuit.finalLengthM(), spec.finalM, 0.5f, "the final leg is the length asked for");

    // Which is the same as saying the entry track passes the target one base leg abeam, on the
    // side the pattern turns toward.
    expectNear(dot(Vec2{0, 0} - pos, perpLeft(entryDir)), spec.baseM, 0.5f,
               "a left pattern keeps the target one base leg off the left wingtip");

    Vec2 rightDir;
    float rightEntryM = 0;
    expect(patternApproachDir(pos, false, spec, track, rightDir, rightEntryM),
           "the right-hand pattern exists too");
    expectNear(dot(Vec2{0, 0} - pos, perpLeft(rightDir * -1.0f)), -spec.baseM, 0.5f,
               "a right pattern keeps it off the right wingtip");

    // Flying the entry leg must not move the pattern: the same construction, from a position
    // further down the same line, has to return the same answer.  This is what makes the picture
    // hold still under the glider instead of swinging round as it closes in.
    for (uint8_t step = 1; step <= 8; step++) {
      const float flown = entryM * (step / 9.0f);
      const Vec2 later = pos + entryDir * flown;
      Vec2 laterDir;
      float laterEntryM = 0;
      expect(patternApproachDir(later, true, spec, entryDir, laterDir, laterEntryM),
             "the pattern still exists further down the entry leg");
      expectNear(bearingOf(laterDir), bearingOf(finalDir), 0.02f,
                 "flying the entry leg does not turn the pattern");
      expectNear(laterEntryM, entryM - flown, 0.5f, "the entry leg shortens by what was flown");
    }

    // Past the point of closest approach the base turn is still ahead, and the construction has
    // to keep saying so rather than flipping to the solution that faces the other way.
    const Vec2 abeam = pos + entryDir * (entryM - 10.0f);
    Vec2 abeamDir;
    float abeamEntryM = 0;
    expect(patternApproachDir(abeam, true, spec, entryDir, abeamDir, abeamEntryM),
           "the pattern exists ten metres before the base turn");
    expectNear(bearingOf(abeamDir), bearingOf(finalDir), 0.05f,
               "and it is still the same pattern");
    expectNear(abeamEntryM, 10.0f, 1.0f, "with ten metres of entry leg left");
  }

  // The whole point of the model: the height it asks for must fall, without exception, every
  // metre the glider flies toward the field -- all the way round the drawn path, entry leg into
  // base turn into final.  The old fixed rectangle could make it *rise*: fly past the drawn
  // downwind entry and it costed a trip back out to it, which is what put swings of several
  // hundred metres on the touchdown readout.
  void testRequirementFallsOnApproach() {
    GlidePolar polar;
    AirMass still;
    TurnModel turns;
    const Vec2 north{0, 1};
    const Vec2 wind{0, -3};
    CircuitSpec spec;
    const Circuit circuit = generateCircuit(north, true, spec);
    const Vec2 baseDir = circuit.baseDir();

    // Right round the path: 400 m of entry leg, then the base leg, then the final leg.
    float previous = 1e9f;
    bool fell = true;
    for (uint8_t step = 0; step <= 30; step++) {
      Vec2 pos;
      if (step <= 10) {
        // Entry leg, running downwind toward the base turn.
        pos = circuit.baseEntry + circuit.downwindDir() * (400.0f - step * 40.0f);
      } else if (step <= 20) {
        pos = circuit.baseEntry + baseDir * ((step - 10) * (spec.baseM / 10.0f));
      } else {
        pos = circuit.finalDir * -(spec.finalM - (step - 20) * (spec.finalM / 10.0f));
      }
      const ApproachSolution s = solveApproach(pos, circuit, 10.0f, wind, polar, still, turns);
      expect(s.valid, "solution around the path is valid");
      if (s.heightRequiredM >= previous) fell = false;
      previous = s.heightRequiredM;
    }
    expect(fell, "requirement falls all the way round the path");

    // And straight in on the extended centreline, which must never dogleg back out to a base turn
    // it has already flown past.
    previous = 1e9f;
    fell = true;
    for (uint8_t step = 0; step <= 12; step++) {
      const Vec2 pos = circuit.finalDir * -(1000.0f - step * 70.0f);
      const ApproachSolution s = solveApproach(pos, circuit, 10.0f, wind, polar, still, turns);
      expect(s.valid, "straight-in solution is valid");
      expect(!s.joinOnBase, "straight in joins the final leg, not the base leg");
      if (s.heightRequiredM >= previous) fell = false;
      previous = s.heightRequiredM;
    }
    expect(fell, "requirement falls all the way down the approach axis");
  }

  // Crossing a corner must not step: what the glider pays a couple of metres before the turn and
  // a couple of metres after it has to be the same answer either side.
  void testCornersAreContinuous() {
    GlidePolar polar;
    AirMass still;
    TurnModel turns;
    const Vec2 north{0, 1};
    const Vec2 wind{0, -3};
    CircuitSpec spec;
    const Circuit circuit = generateCircuit(north, true, spec);
    const Vec2 baseDir = circuit.baseDir();

    // Base to final.
    const ApproachSolution onBase = solveApproach(circuit.finalEntry - baseDir * 2.0f, circuit,
                                                  10.0f, wind, polar, still, turns);
    const ApproachSolution onFinal = solveApproach(circuit.finalDir * -(spec.finalM - 2.0f),
                                                   circuit, 10.0f, wind, polar, still, turns);
    expect(onBase.valid && onFinal.valid, "solutions either side of the base turn are valid");
    expectNear(onBase.heightRequiredM, onFinal.heightRequiredM, 1.5f,
               "requirement is continuous across the base turn");
    expect(onBase.joinOnBase, "two metres before the corner the base leg is still ahead");
    expect(!onFinal.joinOnBase && onFinal.established, "past the corner is the final leg");
    expect(onFinal.offPathM < 1.0f, "on the axis there is no off-path distance");
    expect(onFinal.remainingTurns == 0, "no turn is charged on the axis");

    // Entry leg to base.
    const ApproachSolution beforeBase =
        solveApproach(circuit.baseEntry + circuit.downwindDir() * 2.0f, circuit, 10.0f, wind,
                      polar, still, turns);
    const ApproachSolution atBase = solveApproach(circuit.baseEntry + baseDir * 2.0f, circuit,
                                                  10.0f, wind, polar, still, turns);
    expect(beforeBase.valid && atBase.valid, "solutions either side of the base entry are valid");
    expectNear(beforeBase.heightRequiredM, atBase.heightRequiredM, 2.0f,
               "requirement is continuous across the base entry");
  }

  // Out to one side, the entry leg is real distance and real height, and the off-path measure has
  // to report it so the touchdown band can be widened by it.
  void testOffAxisCosts() {
    GlidePolar polar;
    AirMass still;
    TurnModel turns;
    const Vec2 north{0, 1};
    const Vec2 wind{0, -3};
    CircuitSpec spec;
    const Circuit circuit = generateCircuit(north, true, spec);

    // 300 m out to the circuit side of the final turn: 210 m of that is entry leg to the base
    // turn, and the whole base leg is still to fly.
    const Vec2 abeam = circuit.finalEntry + perpLeft(circuit.finalDir) * 300.0f;
    const ApproachSolution direct =
        solveApproach(circuit.finalEntry, circuit, 10.0f, wind, polar, still, turns);
    const ApproachSolution wide = solveApproach(abeam, circuit, 10.0f, wind, polar, still, turns);

    expect(direct.valid && wide.valid, "both solutions are valid");
    expect(wide.heightRequiredM > direct.heightRequiredM, "flying in from abeam costs more");
    expect(wide.joinOnBase, "abeam of the field joins at the base turn");
    expectNear(wide.offPathM, 300.0f - spec.baseM, 5.0f, "off-path distance is the entry length");
    expectNear(lengthOf(wide.joinPoint - circuit.baseEntry), 0.0f, 1.0f,
               "the join point is the base turn");
    // Straight down the extended base leg there is nothing to turn onto it *from*, so the only
    // turn charged is base to final.
    expect(wide.remainingTurns == 1, "running down the base leg is charged one turn");

    // Arriving at the base turn from downwind is the ordinary case, and that one is two turns.
    const ApproachSolution fromDownwind =
        solveApproach(circuit.baseEntry + circuit.downwindDir() * 200.0f, circuit, 10.0f, wind,
                      polar, still, turns);
    expect(fromDownwind.valid && fromDownwind.joinOnBase, "the downwind arrival joins at base");
    expect(fromDownwind.remainingTurns == 2, "arriving from downwind is charged two turns");
  }

  // Touchdown error is height surplus multiplied by the ground glide, so it must be zero when the
  // height exactly matches what the approach costs, and change sign either side.
  void testTouchdownProjection() {
    GlidePolar polar;
    AirMass still;
    TurnModel turns;
    const Vec2 north{0, 1};
    const Vec2 wind{0, -3};
    CircuitSpec spec;
    const Circuit circuit = generateCircuit(north, true, spec);

    const ApproachSolution solution =
        solveApproach(circuit.finalEntry, circuit, 10.0f, wind, polar, still, turns);
    expect(solution.valid, "final solution is valid");
    expect(solution.finalGroundGlide > 1.0f, "final ground glide is sane");

    const float onProfile = touchdownErrorM(solution.heightRequiredM, solution);
    expectNear(onProfile, 0.0f, 0.01f, "on profile means zero touchdown error");

    const float high = touchdownErrorM(solution.heightRequiredM + 10.0f, solution);
    const float low = touchdownErrorM(solution.heightRequiredM - 10.0f, solution);
    expect(high > 0, "extra height lands long");
    expect(low < 0, "missing height lands short");
    expectNear(high, -low, 0.01f, "touchdown error is symmetric in height");

    // The sensitivity documented in the design: error scales with the glide ratio, which is why
    // the display works in tens of metres.
    expectNear(high / 10.0f, solution.finalGroundGlide, 0.01f, "d(error)/d(height) = glide ratio");
  }

  // Into wind the flattest option is speedbar; downwind it is minimum sink.  Deep brake is the
  // steepest either way.  This is the whole reason the assistant evaluates a curve rather than
  // assuming "more brake means a flatter glide".
  void testGlideEnvelopeInverts() {
    GlidePolar polar;
    AirMass still;
    const Vec2 north{0, 1};

    const GlideEnvelope headwind = solveEnvelope(north, Vec2{0, -4}, polar, still);
    expect(headwind.valid, "headwind envelope is valid");
    expect(headwind.steepest == SpeedSetting::FullBrake, "deep brake is steepest into wind");
    expect(headwind.flattest == SpeedSetting::Bar || headwind.flattest == SpeedSetting::FullBar,
           "bar is flattest into wind");

    const GlideEnvelope tailwind = solveEnvelope(north, Vec2{0, 4}, polar, still);
    expect(tailwind.valid, "tailwind envelope is valid");
    expect(tailwind.steepest == SpeedSetting::FullBrake, "deep brake is steepest downwind");
    expect(tailwind.flattest == SpeedSetting::Brake || tailwind.flattest == SpeedSetting::HandsUp,
           "min sink is flattest downwind");

    expect(tailwind.maxGroundGlide > headwind.maxGroundGlide,
           "downwind glide beats into-wind glide");

    // Asking for more than is available must select the flattest setting on offer.
    const SpeedSetting desperate = bestSettingFor(headwind, 99.0f);
    expect(desperate == headwind.flattest, "unreachable target picks the flattest setting");
  }

  void testLocalFrameRoundTrip() {
    const double refLat = 47.5;
    const double refLon = 11.2;
    const Vec2 offset = offsetFromLatLon(refLat + 0.002, refLon + 0.003, refLat, refLon);
    expect(offset.y > 200.0f && offset.y < 240.0f, "northing is about 222 m");
    expect(offset.x > 190.0f && offset.x < 240.0f, "easting is plausible at 47 degrees");

    double lat = 0;
    double lon = 0;
    latLonFromOffset(offset, refLat, refLon, &lat, &lon);
    expect(fabs(lat - (refLat + 0.002)) < 1e-6, "latitude round trips");
    expect(fabs(lon - (refLon + 0.003)) < 1e-6, "longitude round trips");
  }

}  // namespace

void test_approach_solver(void) {
  failures = 0;

  testPolarShape();
  testPolarLearning();
  testAirMassAsymmetry();
  testCircuitGeometry();
  testPatternFromPosition();
  testWindTriangle();
  testRequirementFallsOnApproach();
  testCornersAreContinuous();
  testOffAxisCosts();
  testTouchdownProjection();
  testGlideEnvelopeInverts();
  testLocalFrameRoundTrip();

  if (failures == 0) {
    Serial.println("Approach solver tests successful.");
  } else {
    Serial.print("Approach solver tests FAILED: ");
    Serial.print(failures);
    Serial.println(" assertion(s).");
  }
}
