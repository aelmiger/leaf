#pragma once

#include <Arduino.h>

#include "navigation/approach_solver.h"

// A landing plan is a landing point plus, optionally, a circuit drawn around it beforehand.
//
// The generated circuit (final into wind, standard leg lengths) is the fallback and the only
// option for an out-landing.  At a site you fly regularly it is the wrong answer, because real
// fields have constraints the vario cannot see: a treeline capping the downwind leg, a road you
// must not cross, a slope that fixes the approach direction whatever the wind is doing.  Those
// plans are authored elsewhere and loaded from the SD card.

namespace landing {

  constexpr uint8_t MAX_LANDING_PLANS = 8;
  constexpr uint8_t MAX_PLAN_NAME_LENGTH = 15;

  enum class CircuitSource : uint8_t {
    Generated,  // built from the landing point and today's wind
    Planned,    // nodes came from a plan file
  };

  struct PlanNode {
    bool valid = false;
    double lat = 0;
    double lon = 0;
  };

  struct LandingPlan {
    bool valid = false;
    char id[24] = "";
    char name[MAX_PLAN_NAME_LENGTH + 1] = "";

    double lat = 0;
    double lon = 0;
    float elevationM = 0;
    bool hasElevation = false;

    // Reference altitude in the fused baro/GPS frame.  Set when the pilot marks the point while
    // standing on it, which is the most accurate way to establish it.
    float referenceAltM = 0;
    bool hasReferenceAlt = false;

    // Approach direction forced by terrain, rather than chosen from the wind.
    bool hasFixedApproach = false;
    float approachBearingRad = 0;

    bool leftCircuit = true;

    // Optional pre-drawn circuit nodes.  Only the base and final turns are geometry now -- the
    // entry leg starts at the glider -- but a drawn downwind node is still read and written so
    // plan files authored against the old model keep round-tripping.
    PlanNode downwindEntry;
    PlanNode baseEntry;
    PlanNode finalEntry;

    // Wind directions (radians east of north, "from") for which this plan is appropriate.
    bool hasWindRange = false;
    float windFromMinRad = 0;
    float windFromMaxRad = 0;

    bool hasDrawnCircuit() const { return baseEntry.valid && finalEntry.valid; }

    void setName(const char* value);
    void setId(const char* value);
  };

  // Owns the set of available plans and the one currently selected.
  class LandingPlanStore {
   public:
    static constexpr const char* filePath() { return "/landing/plans.json"; }

    void reset();

    // Load plans from the SD card.  Safe to call when no file exists.
    bool loadFromCard();

    // Persist the current set back to the card.
    bool saveToCard(String& error);

    uint8_t planCount() const { return planCount_; }
    const LandingPlan& plan(uint8_t index) const;

    bool hasSelection() const { return selected_ >= 0; }
    int8_t selectedIndex() const { return selected_; }
    const LandingPlan* selected() const;
    void select(int8_t index);
    void clearSelection() { selected_ = -1; }

    // Capture the current GPS position (and the fused altitude, if available) as a new landing
    // point, replacing any previous entry created the same way.  This is the "Set LZ here"
    // action, which is at its most accurate when performed standing in the field.
    bool captureHere(bool useCurrentAltitudeAsReference, String& error);

    // Choose the plan whose wind range best matches `windFromRad`.  Returns the chosen index, or
    // -1 when nothing is available.  Never overrides a manual selection.
    int8_t autoSelectForWind(float windFromRad, double lat, double lon);

    bool manualSelection() const { return manualSelection_; }
    void setManualSelection(bool manual) { manualSelection_ = manual; }

    // Build the circuit for the selected plan around the approach direction and circuit side the
    // assistant worked out from the glider's position.  A plan with drawn nodes or a terrain-
    // forced approach bearing overrides both; everything else uses them as given.
    bool buildCircuit(const Vec2& finalDir, bool leftCircuit, const CircuitSpec& spec,
                      Circuit& circuit, CircuitSource& source) const;

   private:
    LandingPlan plans_[MAX_LANDING_PLANS];
    uint8_t planCount_ = 0;
    int8_t selected_ = -1;
    bool manualSelection_ = false;

    int8_t findById(const char* id) const;
  };

  extern LandingPlanStore landingPlans;

}  // namespace landing
