#include "navigation/landing_plan.h"

#include <ArduinoJson.h>
#include <SD_MMC.h>
#include <math.h>
#include <string.h>

#include "instruments/gps.h"
#include "instruments/height_reference.h"
#include "storage/sd_card.h"

namespace landing {

  LandingPlanStore landingPlans;

  namespace {
    constexpr const char* LANDING_DIR = "/landing";
    constexpr const char* TEMP_FILE = "/landing/plans.tmp";
    constexpr const char* SCHEMA = "leaf.landing_plans";
    constexpr const char* HERE_ID = "here";
    constexpr size_t PLANS_MAX_BYTES = 16384;
    // NB: Arduino.h already defines RAD_TO_DEG / DEG_TO_RAD as macros, so these need
    // distinct names.
    constexpr float RAD_PER_DEG = 0.01745329252f;
    constexpr float DEG_PER_RAD = 57.2957795131f;
    constexpr float TWO_PI_F = 6.28318530717959f;

    bool ensureDirectory() { return SD_MMC.exists(LANDING_DIR) || SD_MMC.mkdir(LANDING_DIR); }

    float normalizeAngle(float radians) {
      while (radians < 0) radians += TWO_PI_F;
      while (radians >= TWO_PI_F) radians -= TWO_PI_F;
      return radians;
    }

    // True when `angle` lies inside the arc running clockwise from `from` to `to`.  Handles the
    // wrap at north, so a range of 280..40 degrees behaves the way a pilot would expect.
    bool angleInRange(float angle, float from, float to) {
      angle = normalizeAngle(angle);
      from = normalizeAngle(from);
      to = normalizeAngle(to);
      if (from <= to) return angle >= from && angle <= to;
      return angle >= from || angle <= to;
    }

    bool readNode(JsonObjectConst parent, const char* key, PlanNode& node) {
      JsonObjectConst obj = parent[key];
      if (obj.isNull()) return false;
      const double lat = obj["lat"] | NAN;
      const double lon = obj["lon"] | NAN;
      if (isnan(lat) || isnan(lon)) return false;
      if (lat < -90 || lat > 90 || lon < -180 || lon > 180) return false;
      node.valid = true;
      node.lat = lat;
      node.lon = lon;
      return true;
    }

    void writeNode(JsonObject parent, const char* key, const PlanNode& node) {
      if (!node.valid) return;
      JsonObject obj = parent[key].to<JsonObject>();
      obj["lat"] = node.lat;
      obj["lon"] = node.lon;
    }
  }  // namespace

  void LandingPlan::setName(const char* value) {
    strncpy(name, value ? value : "", MAX_PLAN_NAME_LENGTH);
    name[MAX_PLAN_NAME_LENGTH] = '\0';
  }

  void LandingPlan::setId(const char* value) {
    strncpy(id, value ? value : "", sizeof(id) - 1);
    id[sizeof(id) - 1] = '\0';
  }

  // ============================ store ============================

  void LandingPlanStore::reset() {
    for (uint8_t i = 0; i < MAX_LANDING_PLANS; i++) plans_[i] = LandingPlan();
    planCount_ = 0;
    selected_ = -1;
    manualSelection_ = false;
  }

  const LandingPlan& LandingPlanStore::plan(uint8_t index) const {
    static const LandingPlan empty;
    if (index >= planCount_) return empty;
    return plans_[index];
  }

  const LandingPlan* LandingPlanStore::selected() const {
    if (selected_ < 0 || selected_ >= static_cast<int8_t>(planCount_)) return nullptr;
    return &plans_[selected_];
  }

  void LandingPlanStore::select(int8_t index) {
    if (index < 0 || index >= static_cast<int8_t>(planCount_)) {
      selected_ = -1;
      return;
    }
    selected_ = index;
  }

  int8_t LandingPlanStore::findById(const char* id) const {
    if (!id || !id[0]) return -1;
    for (uint8_t i = 0; i < planCount_; i++) {
      if (strcmp(plans_[i].id, id) == 0) return static_cast<int8_t>(i);
    }
    return -1;
  }

  bool LandingPlanStore::loadFromCard() {
    reset();
    if (!sdcard.isMounted()) return false;
    if (!SD_MMC.exists(filePath())) return true;  // nothing saved yet is not an error

    File file = SD_MMC.open(filePath(), "r");
    if (!file) return false;
    if (file.size() > PLANS_MAX_BYTES) {
      file.close();
      return false;
    }

    JsonDocument doc;
    const DeserializationError parseError = deserializeJson(doc, file);
    file.close();
    if (parseError) return false;

    const char* schema = doc["schema"] | "";
    if (strcmp(schema, SCHEMA) != 0) return false;

    JsonArrayConst planArray = doc["plans"];
    if (planArray.isNull()) return true;

    for (JsonObjectConst entry : planArray) {
      if (planCount_ >= MAX_LANDING_PLANS) break;

      JsonObjectConst lz = entry["lz"];
      if (lz.isNull()) continue;
      const double lat = lz["lat"] | NAN;
      const double lon = lz["lon"] | NAN;
      if (isnan(lat) || isnan(lon)) continue;
      if (lat < -90 || lat > 90 || lon < -180 || lon > 180) continue;

      LandingPlan& plan = plans_[planCount_];
      plan = LandingPlan();
      plan.valid = true;
      plan.lat = lat;
      plan.lon = lon;
      plan.setId(entry["id"] | "");
      plan.setName(entry["name"] | "Landing");

      if (lz["ele_m"].is<float>()) {
        plan.elevationM = lz["ele_m"].as<float>();
        plan.hasElevation = true;
      }
      if (entry["reference_alt_m"].is<float>()) {
        plan.referenceAltM = entry["reference_alt_m"].as<float>();
        plan.hasReferenceAlt = true;
      }

      if (entry["approach_bearing_deg"].is<float>()) {
        plan.approachBearingRad =
            normalizeAngle(entry["approach_bearing_deg"].as<float>() * RAD_PER_DEG);
        plan.hasFixedApproach = true;
      }

      const char* circuitDir = entry["circuit"] | "left";
      plan.leftCircuit = strcmp(circuitDir, "right") != 0;

      JsonObjectConst nodes = entry["nodes"];
      if (!nodes.isNull()) {
        readNode(nodes, "downwind_entry", plan.downwindEntry);
        readNode(nodes, "base_entry", plan.baseEntry);
        readNode(nodes, "final_entry", plan.finalEntry);
      }

      JsonArrayConst windRange = entry["wind_range_deg"];
      if (!windRange.isNull() && windRange.size() == 2) {
        plan.windFromMinRad = normalizeAngle(windRange[0].as<float>() * RAD_PER_DEG);
        plan.windFromMaxRad = normalizeAngle(windRange[1].as<float>() * RAD_PER_DEG);
        plan.hasWindRange = true;
      }

      planCount_++;
    }
    return true;
  }

  bool LandingPlanStore::saveToCard(String& error) {
    if (!sdcard.isMounted()) {
      error = "No SD card.";
      return false;
    }
    if (!ensureDirectory()) {
      error = "Unable to create landing folder.";
      return false;
    }

    JsonDocument doc;
    doc["schema"] = SCHEMA;
    doc["schema_version"] = "v0.1.0";
    JsonArray planArray = doc["plans"].to<JsonArray>();

    for (uint8_t i = 0; i < planCount_; i++) {
      const LandingPlan& plan = plans_[i];
      if (!plan.valid) continue;
      JsonObject entry = planArray.add<JsonObject>();
      entry["id"] = plan.id;
      entry["name"] = plan.name;

      JsonObject lz = entry["lz"].to<JsonObject>();
      lz["lat"] = plan.lat;
      lz["lon"] = plan.lon;
      if (plan.hasElevation) lz["ele_m"] = plan.elevationM;

      if (plan.hasReferenceAlt) entry["reference_alt_m"] = plan.referenceAltM;
      if (plan.hasFixedApproach) {
        entry["approach_bearing_deg"] = plan.approachBearingRad * DEG_PER_RAD;
      }
      entry["circuit"] = plan.leftCircuit ? "left" : "right";

      if (plan.downwindEntry.valid || plan.baseEntry.valid || plan.finalEntry.valid) {
        JsonObject nodes = entry["nodes"].to<JsonObject>();
        writeNode(nodes, "downwind_entry", plan.downwindEntry);
        writeNode(nodes, "base_entry", plan.baseEntry);
        writeNode(nodes, "final_entry", plan.finalEntry);
      }

      if (plan.hasWindRange) {
        JsonArray range = entry["wind_range_deg"].to<JsonArray>();
        range.add(plan.windFromMinRad * DEG_PER_RAD);
        range.add(plan.windFromMaxRad * DEG_PER_RAD);
      }
    }

    if (SD_MMC.exists(TEMP_FILE)) SD_MMC.remove(TEMP_FILE);
    File file = SD_MMC.open(TEMP_FILE, "w", true);
    if (!file) {
      error = "Unable to write landing plans.";
      return false;
    }
    const size_t written = serializeJson(doc, file);
    file.close();
    if (written == 0) {
      SD_MMC.remove(TEMP_FILE);
      error = "Unable to write landing plans.";
      return false;
    }

    if (SD_MMC.exists(filePath()) && !SD_MMC.remove(filePath())) {
      SD_MMC.remove(TEMP_FILE);
      error = "Unable to replace landing plans.";
      return false;
    }
    if (!SD_MMC.rename(TEMP_FILE, filePath())) {
      error = "Unable to replace landing plans.";
      return false;
    }
    return true;
  }

  bool LandingPlanStore::captureHere(bool useCurrentAltitudeAsReference, String& error) {
    GPSPositionSnapshot fix;
    if (!gps.lastValidFix(fix) || !fix.valid) {
      error = "No GPS fix.";
      return false;
    }

    int8_t index = findById(HERE_ID);
    if (index < 0) {
      if (planCount_ >= MAX_LANDING_PLANS) {
        // Reuse the oldest "here" slot rather than refusing outright.
        index = static_cast<int8_t>(planCount_ - 1);
      } else {
        index = static_cast<int8_t>(planCount_);
        planCount_++;
      }
    }

    LandingPlan& plan = plans_[index];
    plan = LandingPlan();
    plan.valid = true;
    plan.setId(HERE_ID);
    plan.setName("LZ Here");
    plan.lat = fix.latitude;
    plan.lon = fix.longitude;
    plan.elevationM = fix.altitudeM;
    plan.hasElevation = true;

    // Marking the point while standing on it is the accurate path: the reference altitude comes
    // from the same fused estimate that will later measure height above it, so the two share
    // their errors and largely cancel.
    if (useCurrentAltitudeAsReference && heightReference.valid()) {
      plan.referenceAltM = heightReference.fusedAltM();
      plan.hasReferenceAlt = true;
    }

    selected_ = index;
    manualSelection_ = true;

    String saveError;
    if (!saveToCard(saveError)) {
      // The point is still usable for this flight even if it could not be persisted.
      error = saveError;
      return true;
    }
    return true;
  }

  int8_t LandingPlanStore::autoSelectForWind(float windFromRad, double lat, double lon) {
    if (manualSelection_ && selected_ >= 0) return selected_;
    if (planCount_ == 0) return -1;

    int8_t best = -1;
    double bestDistance = 0;
    float bestBearingError = 0;

    for (uint8_t i = 0; i < planCount_; i++) {
      const LandingPlan& plan = plans_[i];
      if (!plan.valid) continue;

      const double distance = gps.distanceBetween(lat, lon, plan.lat, plan.lon);

      // A plan whose wind window excludes today's wind is only a candidate if nothing better
      // turns up; prefer matching plans at the same site.
      const bool windMatches =
          !plan.hasWindRange || angleInRange(windFromRad, plan.windFromMinRad, plan.windFromMaxRad);

      float bearingError = 0;
      if (plan.hasFixedApproach) {
        // Final is flown into wind, so the ideal approach bearing is the wind's "from" bearing.
        bearingError = fabsf(wrapAngle(plan.approachBearingRad - windFromRad));
      }

      if (best < 0) {
        best = static_cast<int8_t>(i);
        bestDistance = distance;
        bestBearingError = windMatches ? bearingError : bearingError + TWO_PI_F;
        continue;
      }

      const float score = windMatches ? bearingError : bearingError + TWO_PI_F;
      // Nearest site wins first; within a site, the best-aligned plan wins.
      if (distance < bestDistance - 500.0) {
        best = static_cast<int8_t>(i);
        bestDistance = distance;
        bestBearingError = score;
      } else if (distance < bestDistance + 500.0 && score < bestBearingError) {
        best = static_cast<int8_t>(i);
        bestDistance = distance;
        bestBearingError = score;
      }
    }

    selected_ = best;
    return best;
  }

  bool LandingPlanStore::buildCircuit(const Vec2& finalDir, bool leftCircuit,
                                      const CircuitSpec& spec, Circuit& circuit,
                                      CircuitSource& source) const {
    const LandingPlan* plan = selected();
    if (!plan || !plan->valid) return false;

    Vec2 approachDir = finalDir;
    bool side = leftCircuit;
    if (plan->hasFixedApproach) {
      approachDir = unitFromBearing(plan->approachBearingRad);
      side = plan->leftCircuit;
    }

    if (plan->hasDrawnCircuit()) {
      circuit.leftCircuit = plan->leftCircuit;
      circuit.baseEntry =
          offsetFromLatLon(plan->baseEntry.lat, plan->baseEntry.lon, plan->lat, plan->lon);
      circuit.finalEntry =
          offsetFromLatLon(plan->finalEntry.lat, plan->finalEntry.lon, plan->lat, plan->lon);

      // The drawn final leg defines the approach direction; the geometry does not get a vote when
      // the pilot has already decided where the trees are.
      const Vec2 drawnFinal = Vec2{0, 0} - circuit.finalEntry;
      const float len = lengthOf(drawnFinal);
      circuit.finalDir = len > 1.0f ? Vec2{drawnFinal.x / len, drawnFinal.y / len} : approachDir;
      source = CircuitSource::Planned;
      return true;
    }

    circuit = generateCircuit(approachDir, side, spec);
    source = plan->hasFixedApproach ? CircuitSource::Planned : CircuitSource::Generated;
    return true;
  }

}  // namespace landing
