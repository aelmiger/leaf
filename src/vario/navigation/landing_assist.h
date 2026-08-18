#pragma once

#include <Arduino.h>

#include "navigation/approach_solver.h"
#include "navigation/landing_plan.h"

struct WindEstimate;

namespace landing {

  // Two things decide whether the assistant says anything, and neither asks the pilot to fly a
  // particular shape:
  //
  //   candidacy   pure geometry - is a landing point close enough and low enough to matter?
  //   arming      are we on the way down?  a descent test plus an explicit not-climbing test
  //
  // Everything after that is one number: the height needed to fly the pattern that starts where
  // the glider is now -- entry leg, base leg, final leg.  Above it there is surplus and the only
  // question is how to spend it; below it the field is not reachable that way.  Circling
  // detection is an enrichment that turns the surplus into a count, and is never a prerequisite
  // for guidance.
  enum class AssistState : uint8_t {
    Off = 0,        // no landing point, or the pilot disarmed for this flight
    Standby = 1,    // point selected, but too far away or too high to be relevant
    Armed = 2,      // on the way down; guidance live
    Suspended = 3,  // armed, then started climbing again - the low-save case
    Final = 4,      // established on the approach axis
    Flare = 5,      // below the hard floor; everything is switched off
    Base = 6,       // on the base leg, one turn from final
  };

  // Which leg of the pattern the glider is actually flying, as opposed to which one the plan says
  // it should join next.  A pilot who flies the pattern gets told they are on it; one who does
  // not, is not.
  enum class PathLeg : uint8_t {
    Entry = 0,
    Base = 1,
    Final = 2,
  };

  // What the pilot is being told to do right now, in priority order.
  enum class Command : uint8_t {
    None = 0,
    Standby,
    Armed,
    Circles,     // "n MORE"
    LastCircle,  // "LAST"
    GoNow,       // the surplus is spent: start the approach
    Speed,       // a speed setting is being requested
    Short,       // not enough height to fly the pattern at all
    Flare,
  };

  struct LandingGuidance {
    AssistState state = AssistState::Off;
    Command command = Command::None;

    bool hasPlan = false;
    const char* planName = "";
    CircuitSource circuitSource = CircuitSource::Generated;

    // Approach solution
    bool solutionValid = false;
    float heightAboveLzM = 0;
    float distanceToLzM = 0;
    float heightRequiredM = 0;
    float touchdownErrorM = 0;  // positive long, negative short
    float touchdownBandM = 20;  // one sigma, mapped through the glide ratio
    bool onTarget = false;
    // False when the band has grown wider than the number is worth: too far off the drawn route
    // for the walk to mean anything, or no wind estimate yet.  The page shows "--" instead of a
    // figure, and no long/short cue fires.  A number nobody should act on is worse than none.
    bool touchdownUsable = false;
    // The circuit is drawn for calm air until the wind estimator has something to say.
    bool circuitProvisional = false;

    // Height in hand over what the approach actually needs.  This is the quantity the whole
    // feature is about; everything else on the screen is a way of expressing it.
    float surplusM = 0;
    bool established = false;  // inside the final leg, tracking the approach
    PathLeg leg = PathLeg::Entry;

    // How far the glider is from the plan it is being shown: cross-track from the entry line
    // before the base turn, distance to the leg being flown after it.  This is the figure the
    // touchdown band widens by, and it is zero while the pattern is still being drawn around the
    // glider -- which is correct, because then there is nothing to deviate from yet.
    float deviationM = 0;

    // True when the pattern has been given up and the plan is simply the straight line to the
    // target.  Everything else on the screen keeps its meaning -- the final leg is that line, and
    // long/short is measured along it.
    bool directToTarget = false;

    // True once the pattern has stopped being rebuilt around the glider and become the plan it is
    // flying.  Until then the entry leg starts underneath it by construction, so every number is
    // conditional on joining -- which is exactly what the display says while this is false.
    bool patternCommitted = false;

    // Circling
    bool circling = false;
    uint8_t circlesRemaining = 0;
    float lossPerCircleM = 0;
    float exitBearingRad = 0;

    // Speed guidance (final approach only)
    bool speedValid = false;
    SpeedSetting speed = SpeedSetting::HandsUp;
    // No S-turn cue, deliberately.  Height that has to be lost belongs in the circuit -- that is
    // what the legs are for -- and an assistant willing to say "S-turn it off" makes every short
    // straight line look flyable, so it reaches for one instead of for the pattern that would
    // have landed the glider properly.  Being above the envelope now shows up where it belongs,
    // as a long touchdown, and the answer to it is to fly the legs.
    bool aboveEnvelope = false;  // cannot descend fast enough at any speed
    bool unreachable = false;  // cannot glide far enough at any speed

    // Context for drawing
    Circuit circuit;
    // Where the entry leg from the glider's own position meets the drawn path.  The page draws
    // its plan through this point, so what is on the screen is the route that was costed.
    Vec2 joinPointM;
    bool joinOnBase = false;
    Vec2 positionM;
    float trackRad = 0;
    float windSpeedMps = 0;
    float windFromRad = 0;
    bool windValid = false;

    // Guidance tiers
    bool manoeuvreCuesAllowed = true;  // suppressed below MANOEUVRE_FLOOR_M
    bool advisoryAllowed = true;       // suppressed below HARD_FLOOR_M
  };

  class LandingAssist {
   public:
    // --- tiered floor ---------------------------------------------------------------------
    // A turn at 30 m is a categorically different thing from a handful of brake, so the two
    // stop at different heights.  Manoeuvre cues (turn gates, S-turn, extend) end at 30 m
    // because low turns are what kill people.  Speed advice and the long/short number continue
    // to 5 m with a widened band, because braking on final is an ordinary continuous input and
    // cutting it early removes the advice exactly when it is easiest to act on.
    static constexpr float MANOEUVRE_FLOOR_M = 30.0f;
    static constexpr float HARD_FLOOR_M = 5.0f;

    // --- candidacy ------------------------------------------------------------------------
    static constexpr float CANDIDATE_RADIUS_M = 2000.0f;
    // Multiple of the approach requirement below which a landing point is worth guiding to.  The
    // requirement is now the cost of the gate and the last leg rather than of a whole circuit --
    // a much smaller number -- so the old factor of 2.5 left the assistant sitting in standby
    // through most of the descent it exists to help with.
    static constexpr float CANDIDATE_HEIGHT_FACTOR = 4.0f;

    // --- arming ---------------------------------------------------------------------------
    static constexpr float DESCENT_WINDOW_S = 60.0f;
    static constexpr float CLIMB_WINDOW_S = 120.0f;
    static constexpr float ARM_DESCENT_M = 10.0f;    // must have lost this much over the window
    static constexpr float ARM_MAX_CLIMB_M = 15.0f;  // and not gained more than this
    static constexpr float SUSPEND_CLIMB_M = 30.0f;

    // --- on a leg ---------------------------------------------------------------------------
    // How far off a leg, and how far off its heading, the glider may be and still be called as
    // flying it.  Generous on purpose, and the reason is targeting rather than tidiness: calling
    // a glider "on final" costs it the metres of final still ahead, while calling the same glider
    // "on the entry leg" costs it a run out to a base turn behind its shoulder.  When the pilot
    // is plainly going to fly in, the first of those is the better prediction of where they will
    // touch down, so a leg is claimed whenever claiming it improves the answer.  A leg length is
    // the corridor, which is as wide as the pattern itself.
    static constexpr float LEG_CORRIDOR_M = 90.0f;
    static constexpr float LEG_TRACK_TOLERANCE_RAD = 1.047f;  // 60 degrees
    static constexpr float LEG_OVERSHOOT_M = 30.0f;

    // Being on final is also what gates the speed advice, and the tolerances above are
    // deliberately the ones used for that too.  An earlier, tighter pair of corridors -- 60 m and
    // 35 degrees -- never matched once in five minutes of a recorded flight, so every cue behind
    // them was unreachable and the pilot got a holding screen all the way to the ground.
    static constexpr float ENTRY_MAX_TURN_RATE_DEG_S = 8.0f;

    // --- the pattern ------------------------------------------------------------------------
    // The pattern is rebuilt from the glider's position every update, right up until the base
    // turn -- and then it has to stop.  The construction works by putting the target a fixed
    // distance abeam of the entry track, and on the base leg that distance is precisely what is
    // being flown away, so carrying on would swing the pattern round the glider exactly when it
    // is committed to it.  Inside this much entry leg, the pattern the glider is flying is the
    // pattern it keeps.
    static constexpr float PATTERN_LOCK_ENTRY_M = 25.0f;

    // …and it is given up again only when the glider spends this long this far off it, which
    // after committing means the pilot has flown somewhere else entirely and a fresh plan is
    // worth more than a stale one.  The dwell matters: without it a single wide turn re-plans the
    // pattern, and re-planning is the one thing that makes every reading conditional again.
    static constexpr float PATTERN_ABANDON_M = 150.0f;
    static constexpr float PATTERN_ABANDON_S = 4.0f;

    // Committing on entry length alone is not enough, and the geometry says why: solved fresh
    // from a position out in the circuit, the entry leg is never shorter than the final leg, so
    // that test only ever fires for a pilot flying the drawn line exactly.  Everyone else stayed
    // on a pattern that re-planned around them every update -- permanently "if you join", never
    // on base, never on final.  So heading at the base turn for a few seconds commits it too, and
    // so does running out of surplus, which is the moment the approach starts whatever the pilot
    // is pointing at.
    static constexpr float PATTERN_COMMIT_S = 3.0f;

    // …from inside the field's neighbourhood, and only while the wings are level enough to call
    // it straight flight.  A glider a kilometre out is not on an approach yet, and one still
    // turning is still deciding.
    static constexpr float PATTERN_COMMIT_RANGE_M = 800.0f;
    static constexpr float PATTERN_COMMIT_TURN_RATE = 0.20f;  // rad/s, about 11 deg/s

    // How far past a whole circle the count has to go before it is allowed to change.
    static constexpr float CIRCLE_COUNT_HYSTERESIS = 0.2f;

    // How much less turning the other circuit direction has to need before that alone decides
    // which way the pattern goes.  A full radian, because a picture that mirrors itself under the
    // pilot twice on an approach is worse than either version of it, and the glider's track is
    // the least stable input the choice has.
    static constexpr float SIDE_SWITCH_MARGIN_RAD = 1.0f;

    // Below that margin the two sides are equally easy to join, and the landing direction decides
    // instead: the final legs of the two patterns are 2*asin(base/range) apart, which is tens of
    // degrees on the approach, so one of them is meaningfully more into wind than the other.
    // Wind is also far steadier than ground track, so a choice made on it stays made -- which is
    // the actual cure for the picture flipping sides, rather than a wider margin on a criterion
    // that was never going to settle.
    static constexpr float SIDE_WIND_MARGIN_MPS = 0.5f;

    // --- giving up on the pattern ------------------------------------------------------------
    // A pattern that costs more height than the glider has is not a plan, it is a wish, and
    // drawing it does real harm: the construction keeps solving for a fixed distance abeam, so as
    // the field gets closer the entry leg swings away from the glider's track until the picture
    // is telling a pilot on short final to turn round and fly north.  On the recorded winch
    // flight that is exactly what it did for the last forty seconds.
    //
    // So when the height will not buy the circuit, the circuit stops being the plan and the
    // straight line to the target takes over.  It is the same machinery -- a pattern with no
    // entry leg and no base leg, whose final leg is the line from here to the field -- which is
    // why the legs, the touchdown figure and the speed advice all keep working across the switch.
    //
    // Which one is flown is settled by the only question that matters: which of them lands nearer
    // the target.  Earlier versions asked instead whether the circuit was still affordable, and
    // that is the wrong question in the direction that matters most -- a glider high and close is
    // *more* likely to make a straight line "work" and less likely to land anywhere near the
    // point, so it was being handed a short line and told to hold deep brake while the circuit it
    // was already flying would have overshot by less.
    //
    // Comparing predicted touchdowns handles both ends with one rule: too low, and the circuit
    // misses short by more than the line does, so the line wins; too high, and the line overshoots
    // by more than the circuit does, so the circuit keeps it.  The margin is applied against
    // whichever plan is current, which is the hysteresis.
    static constexpr float DIRECT_BETTER_BY_M = 15.0f;

    // The two kinds of miss are not worth the same, so they are not compared as if they were.
    // Landing long puts the glider further into a field it has reached; landing short puts it in
    // whatever is in front of that field.  Weighting a short miss makes the line win earlier in
    // the one case where being late about it is expensive -- the circuit no longer reaching --
    // without making it any keener when the glider is high, where a straight line is the worse
    // plan and the extra weight never applies.
    static constexpr float SHORT_MISS_WEIGHT = 2.0f;

    // On final but well off to the side of the drawn axis, the line wins without being compared
    // at all.  What the circuit is offering there is a dogleg -- slide across to the axis, then
    // fly down it -- and no pilot on short final flies that; they fly at the field.  Drawing the
    // dogleg makes the picture disagree with the approach actually being flown, which is the one
    // thing it must never do.
    static constexpr float DIRECT_OFF_AXIS_M = 40.0f;

    // …and the line still has to land in roughly the direction the circuit meant to.  The
    // circuit's final leg is the landing direction the pilot has effectively chosen; a straight
    // line half a right angle off it is a different landing, not a shortcut to the same one.
    static constexpr float DIRECT_ALIGNMENT_RAD = 0.87f;  // 50 degrees

    // …and the pattern is given up outright when the field is closer than the smallest pattern
    // that can be drawn around it.  At that range the glider is landing, not planning.
    static constexpr float DIRECT_RANGE_FACTOR = 1.5f;

    // Nothing that shortens the route may fire at all until the glider has been within this of
    // the *turn* onto the base leg -- the corner, not the leg.  This is the gate that matters,
    // and it governs the generous leg tests as much as the straight line: cutting the corner is
    // cutting the corner whether it is dressed up as "you are on final now" or as "fly direct".
    // Before that turn the circuit is the plan, in the picture and in the arithmetic, because
    // everything about it -- the height it burns, the direction it lands in -- is the reason the
    // pilot is flying a circuit rather than a straight line at the field.
    static constexpr float BASE_REACHED_M = 90.0f;

    // The one exception, and it has to be one: a glider genuinely established on the final leg is
    // on final however it got there.  Tight, because this test runs before the base turn has been
    // reached and a loose one would let any glider pointed at the field claim it.
    static constexpr float ESTABLISHED_CORRIDOR_M = 45.0f;
    static constexpr float ESTABLISHED_TRACK_RAD = 0.611f;  // 35 degrees

    // The legs shrink rather than degenerating when there is no room for full ones.  Below about
    // one and a half base legs of range, a full-size pattern cannot be drawn with the entry leg
    // ahead of the glider at all, and the construction starts producing right angles across the
    // field.  Scaled down it still fits, still turns the same way, and still lands along a leg
    // instead of along whatever heading the glider happened to have.
    static constexpr float PATTERN_FIT_FACTOR = 0.7071f;  // 1 / sqrt(2)
    static constexpr float MIN_PATTERN_LEG_M = 30.0f;

    // --- estimate conditioning --------------------------------------------------------------
    // The wind estimator needs turns, and a landing approach is straight legs, so its answer
    // arrives late and in one step.  Feeding that step straight into the circuit moves the drawn
    // legs -- and every number derived from them -- hundreds of metres between one update and the
    // next.  The circuit follows a tracked wind instead, so the picture morphs over seconds.
    static constexpr float WIND_TRACK_TAU_S = 10.0f;

    // …and the circuit stays provisional until the tracked wind has had time to catch up with the
    // estimate, because a circuit still growing from calm toward the real wind is not something to
    // quote a touchdown point against.
    static constexpr float WIND_SETTLE_S = 20.0f;

    // Fraction of the off-path distance folded into the touchdown band.  A pilot rejoining from
    // 200 m off the circuit will not fly the straight line the walk assumed; a quarter of that
    // distance is a fair statement of how little the resulting number is worth.
    static constexpr float OFF_PATH_BAND_FACTOR = 0.25f;

    // Band above which the touchdown figure stops being reported at all.
    static constexpr float MAX_USEFUL_BAND_M = 75.0f;

    // …and how many band-widths outside it the projection may be before it stops being a landing
    // prediction at all.  Far enough out, "you would overfly by 460 m" is not a statement about
    // where the glider will touch down; it is a statement that there is a great deal of height
    // still to lose, which the circle count and the command band already make.
    static constexpr float MAX_USEFUL_BANDS = 3.0f;

    // The touchdown figure is rebuilt from scratch five times a second against a route that
    // changes shape whenever the phase advances, so it steps.  A short time constant turns those
    // steps into ramps without adding lag worth worrying about: at 5 Hz this is about seven
    // samples, and the number is quoted in tens of metres anyway.
    static constexpr float TOUCHDOWN_TAU_S = 1.5f;

    // How much better matched a speed setting has to be before the assistant asks the pilot to
    // change to it.  Neighbouring settings sit roughly one glide unit apart where it matters, so
    // this is a little under half a step -- enough to stop the advice chattering across a
    // boundary, small enough that a real change of demand still moves it.
    static constexpr float SPEED_CHANGE_MARGIN = 0.4f;

    void reset();

    // Called at 5 Hz from the task manager.  Turn cues want sub-second latency: at 13 m/s of
    // downwind ground speed, a 1 Hz update is 13 m of error on the most timing-sensitive call
    // in the feature.
    void update();

    const LandingGuidance& guidance() const { return guidance_; }

    // Text for the command band, plus an optional countdown in seconds (negative when none).
    const char* commandText() const;
    int8_t commandCountdownS() const { return countdownS_; }

    // Short phase label for the status row.
    const char* stateText() const;

    bool isActive() const;

    // Manual control.  A disarm is sticky for the rest of the flight: a pilot scratching low
    // over the landing field has already said they are not landing by staying up, and being
    // re-armed ninety seconds later would be nagging.
    void armManually();
    void disarm();
    bool disarmedByPilot() const { return disarmedByPilot_; }

    const GlidePolar& polar() const { return polar_; }

   private:
    struct CircleDetector {
      bool active = false;
      int8_t direction = 0;  // +1 right, -1 left
      float accumulatedDeg = 0;
      float reversalDeg = 0;
      float lastCourseDeg = 0;
      bool haveCourse = false;
      float circleStartAltM = 0;
      float lossPerCircleM = 0;
      // Measured period of a circle.  Needed because a circle in wind is also a translation, and
      // how far it carries the glider is what decides whether the next one is affordable.
      float secondsPerCircle = 0;
      uint32_t circleStartMs = 0;
      uint8_t completedCircles = 0;
      uint32_t lastProgressMs = 0;

      void reset();
      // Returns true when a full circle completed on this call.
      bool update(float courseDeg, float altM, uint32_t nowMs);
    };

    // One second of altitude history, kept for two minutes, for the descent and climb tests.
    static constexpr uint8_t ALT_HISTORY_S = 120;

    void pushAltitudeSample(float altM, uint32_t nowMs);
    bool altitudeChangeOver(float seconds, float& changeM) const;

    bool readFix(double& lat, double& lon, float& trackRad, float& groundSpeedMps) const;
    void updatePolarLearning(float dtSeconds, bool turning);

    // Airspeed the walk should plan at: what the pilot is actually flying, smoothed, rather than
    // nominal trim.  The air-mass estimate is already derived from the live airspeed, so planning
    // at trim leaves the two halves of the sink calculation disagreeing.
    float planAirspeed() const;
    // Follow the wind estimate with a time constant, and the live airspeed with it.
    void trackConditions(const WindEstimate& wind, float dtSeconds);
    // Bank implied by the observed turn rate, used to separate a wing's own extra sink in a turn
    // from air that is genuinely going down.
    float bankFromTurnRateRad(float airspeedMps) const;

    // Hold the current speed advice until a different setting is clearly the better match.
    SpeedSetting steadySpeed(const GlideEnvelope& envelope, float requiredGlide,
                             SpeedSetting proposed);

    // Rebuild the pattern around the glider unless it is locked, and choose which way round it
    // goes.  Returns the entry leg length still to fly.
    float updatePattern(const Vec2& positionM, float trackRad, const Vec2& windVectorMps);

    // Which leg of the pattern the glider is flying, decided before the walk is costed so the
    // walk can be told to route straight in when that is what is happening.  `afterBaseTurn`
    // opens the generous tests; without it only a glider truly established on final counts.
    PathLeg classifyLeg(const Vec2& positionM, float trackRad, const Circuit& circuit,
                        bool afterBaseTurn) const;

    // The degenerate pattern used once the circuit has been given up: no entry leg, no base leg,
    // and a final leg that is the straight line from the glider to the target.
    Circuit directCircuit(const Vec2& positionM) const;

    bool evaluateCandidacy(float distanceM, float heightM, float entryHeightM) const;
    bool evaluateArming() const;
    void updateTrackSteadiness(float trackRad, float groundSpeedMps, float dtSeconds);

    void buildCommand(float groundSpeedMps);
    void playCueSounds();

    LandingGuidance guidance_;
    GlidePolar polar_;
    AirMass air_;
    TurnModel turns_;
    CircleDetector circles_;

    // The pattern currently being shown, held between updates so it can be locked at the base
    // turn and so each rebuild has the previous entry direction to steer by.
    bool havePattern_ = false;
    bool patternLocked_ = false;
    bool haveCircleCount_ = false;
    uint8_t lastCircleCount_ = 0;
    float patternCommitS_ = 0;
    float patternOffS_ = 0;
    bool directToTarget_ = false;
    bool reachedBaseTurn_ = false;
    CircuitSpec patternSpec_;
    bool patternLeft_ = true;
    Vec2 patternFinalDir_{0, 1};
    Vec2 patternEntryDir_{0, 1};

    AssistState state_ = AssistState::Off;
    bool disarmedByPilot_ = false;
    bool manualArm_ = false;

    int8_t countdownS_ = -1;
    char commandBuffer_[12] = "";

    uint32_t lastUpdateMs_ = 0;
    uint32_t lastAltSampleMs_ = 0;
    int16_t altHistoryM_[ALT_HISTORY_S] = {0};
    uint8_t altHistoryCount_ = 0;
    uint8_t altHistoryNext_ = 0;

    float armedAltM_ = 0;
    float minAltSinceArmedM_ = 0;

    // Kept for the bank estimate that tells a wing's extra sink in a turn from sinking air.
    float straightSeconds_ = 0;
    float lastTrackRad_ = 0;
    bool haveLastTrack_ = false;
    float turnRateRadPerS_ = 0;

    // Tracked wind and airspeed the circuit and the walk are built from.  Deliberately separate
    // from the estimator's live output, which steps.
    bool haveCircuitWind_ = false;
    float circuitWindSpeedMps_ = 0;
    float circuitWindFromRad_ = 0;
    float windSettledSeconds_ = 0;
    bool havePlanAirspeed_ = false;
    float planAirspeedMps_ = 0;

    // Smoothed outputs, so the page is not redrawing a different answer every frame.
    bool haveTouchdown_ = false;
    float smoothedTouchdownM_ = 0;
    bool haveHeldSpeed_ = false;
    SpeedSetting heldSpeed_ = SpeedSetting::HandsUp;

    // Cue edge tracking, so each sound fires once rather than repeating.
    bool announcedArmed_ = false;
    bool announcedShort_ = false;
    bool announcedLong_ = false;
    uint8_t announcedCircles_ = 0xFF;
    bool announcedEstablished_ = false;
  };

  extern LandingAssist landingAssist;

}  // namespace landing
