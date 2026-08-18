#include "ui/display/pages/primary/page_landing.h"

#include <Arduino.h>
#include <U8g2lib.h>
#include <math.h>

#include "hardware/buttons.h"
#include "logging/log.h"
#include "navigation/landing_assist.h"
#include "power.h"
#include "ui/audio/sound_effects.h"
#include "ui/audio/speaker.h"
#include "ui/display/display.h"
#include "ui/display/display_fields.h"
#include "ui/display/fonts.h"
#include "ui/display/utils.h"
#include "ui/settings/settings.h"

using landing::AssistState;
using landing::landingAssist;
using landing::LandingGuidance;
using landing::Vec2;

namespace {

  // The page owns y=24..176.  The header above it carries the clock, the ground track and the
  // ground speed; the footer below it carries the battery, the card and the flight timer.
  //
  // Four bands, in the order they are read on an approach:
  //
  //   what to do        the command, inverted, so the eye finds it without looking
  //   how it is going   height above the field, and where the touchdown lands
  //   where I am        the plan view, with the wind and the circles still to fly on it
  //   which field       distance to it and its name
  //
  // Height above the field is the number that used to be missing altogether: the pilot had the
  // vario's altitude and the field's elevation and was left to subtract them on final.  It is
  // now half the hero row, because every other number on the page is derived from it.
  constexpr int16_t SCREEN_W = 96;

  constexpr int16_t BAND_Y = 24;
  constexpr int16_t BAND_H = 20;
  constexpr int16_t BAND_TEXT_BASELINE = 39;

  constexpr int16_t HERO_TOP = 44;
  constexpr int16_t HERO_LABEL_BASELINE = 50;
  constexpr int16_t HERO_VALUE_BASELINE = 68;
  constexpr int16_t HERO_SPLIT_X = 47;
  constexpr int16_t HERO_RULE_Y = 70;

  constexpr int16_t PICTURE_TOP = 72;
  constexpr int16_t PICTURE_BOTTOM = 148;

  // The top strip of the picture belongs to the phase tag and the wind, and the map is fitted
  // below it.  Sharing the space instead cost a collision: the map anchors its furthest-ahead
  // point just under the top edge, which on a wide approach is the landing target itself, and it
  // landed underneath the wind arrow.
  constexpr int16_t MAP_TOP = PICTURE_TOP + 14;

  // Radius of the outermost ring of the landing target, which the fit has to leave room for: the
  // target is normally the furthest-ahead thing on the picture, so wherever the fit puts that
  // point, the rings around it end up above it.
  constexpr int16_t TARGET_RADIUS = 12;

  // The rule sits four pixels clear of the row below it: leaf_6x10 is ten pixels of glyph above
  // its baseline, so a rule any closer runs into the tops of the digits.
  constexpr int16_t FOOT_RULE_Y = 150;
  constexpr int16_t FOOT_BASELINE = 164;

  // The footer (battery, card, timer) owns everything from y=176 down, so the touchdown bar has
  // to finish above it.
  constexpr int16_t BAR_Y = 167;
  constexpr int16_t BAR_H = 7;
  constexpr float BAR_FULL_SCALE_M = 150.0f;

  enum LandingPageItem : uint8_t {
    cursor_landingPage_none,
    cursor_landingPage_assist,
    cursor_landingPage_timer,
  };
  constexpr uint8_t LANDING_CURSOR_MAX = cursor_landingPage_timer;
  constexpr uint8_t LANDING_CURSOR_TIMEOUT = 8;
  int8_t landingPageCursor = cursor_landingPage_none;
  uint8_t landingPageCursorTimeCount = 0;

  constexpr float FEET_PER_METER = 3.28084f;

  // ---------------------------------------------------------------- text helpers

  void printCentered(int16_t baselineY, const char* text) {
    const int16_t width = u8g2.getStrWidth(text);
    u8g2.setCursor((SCREEN_W - width) / 2, baselineY);
    u8g2.print(text);
  }

  void printRightAligned(int16_t rightX, int16_t baselineY, const char* text) {
    const int16_t width = u8g2.getStrWidth(text);
    u8g2.setCursor(rightX - width, baselineY);
    u8g2.print(text);
  }

  // ---------------------------------------------------------------- zones

  // ---------------------------------------------------------------- zone: the command

  void drawCommandBand(const LandingGuidance& guidance) {
    u8g2.drawBox(0, BAND_Y, SCREEN_W, BAND_H);

    const char* text = landingAssist.commandText();
    if (text == nullptr || text[0] == '\0') return;

    char buffer[16];
    const int8_t countdown = landingAssist.commandCountdownS();
    if (countdown >= 0) {
      snprintf(buffer, sizeof(buffer), "%s %ds", text, countdown);
    } else {
      snprintf(buffer, sizeof(buffer), "%s", text);
    }

    u8g2.setDrawColor(0);
    // leaf_6x12 and not one of the taller faces: the bigger numeral fonts carry digits and units
    // only, and a command band is words.
    u8g2.setFont(leaf_6x12);
    printCentered(BAND_TEXT_BASELINE, buffer);
    u8g2.setDrawColor(1);
    (void)guidance;
  }

  // ---------------------------------------------------------------- zone: the two numbers

  // Height above the landing point, in the pilot's altitude units.  Deliberately not rounded to
  // tens: on short final the difference between 18 and 12 is the whole decision, and unlike the
  // touchdown projection this number is measured rather than predicted.
  void drawHeightCell(const LandingGuidance& guidance) {
    u8g2.setFont(leaf_5h);
    u8g2.setCursor(1, HERO_LABEL_BASELINE);
    u8g2.print("HEIGHT");

    char value[8];
    const char* unit = "m";
    if (settings.units_alt) {
      unit = "ft";
      snprintf(value, sizeof(value), "%d",
               static_cast<int>(roundf(guidance.heightAboveLzM * FEET_PER_METER)));
    } else {
      snprintf(value, sizeof(value), "%d", static_cast<int>(roundf(guidance.heightAboveLzM)));
    }

    u8g2.setFont(leaf_5h);
    const int16_t unitWidth = u8g2.getStrWidth(unit);
    u8g2.setFont(leaf_10x17);
    const int16_t valueWidth = u8g2.getStrWidth(value);

    const int16_t right = HERO_SPLIT_X - 2;
    u8g2.setCursor(right - unitWidth - valueWidth, HERO_VALUE_BASELINE);
    u8g2.print(value);
    u8g2.setFont(leaf_5h);
    u8g2.setCursor(right - unitWidth, HERO_VALUE_BASELINE);
    u8g2.print(unit);
  }

  // Where the glider is going to reach the ground, relative to the point.  The word goes in the
  // label row so the number can have the big font to itself.
  void drawTouchdownCell(const LandingGuidance& guidance) {
    const bool quotable = guidance.solutionValid && guidance.touchdownUsable;
    const char* label = "TOUCHDOWN";
    if (quotable && !guidance.onTarget) label = guidance.touchdownErrorM > 0 ? "LONG" : "SHORT";

    u8g2.setFont(leaf_5h);
    printRightAligned(SCREEN_W - 2, HERO_LABEL_BASELINE, label);

    char value[8];
    const char* unit = "";
    if (!quotable) {
      // "--" covers both "no solution" and "a solution too uncertain to quote".  A pilot at 90 m
      // acts on whatever number is on the screen, so a figure the assistant cannot stand behind
      // is worse than an honest blank.
      snprintf(value, sizeof(value), "--");
    } else if (guidance.onTarget) {
      snprintf(value, sizeof(value), "ON");
    } else {
      const float magnitude = fabsf(guidance.touchdownErrorM);
      if (settings.units_distance) {
        unit = "ft";
        snprintf(value, sizeof(value), "%d",
                 static_cast<int>(roundf(magnitude * FEET_PER_METER / 10.0f)) * 10);
      } else {
        // Touchdown error is height error multiplied by the glide ratio, so a metre-precise
        // readout would be a fiction.  Round to ten metres and mean it.
        unit = "m";
        snprintf(value, sizeof(value), "%d", static_cast<int>(roundf(magnitude / 10.0f)) * 10);
      }
    }

    // The tall faces carry digits and units and nothing else, so "ON" and "--" have to be set in
    // a text font.  Drawn in the big one they simply do not appear, which is how an empty cell
    // ends up on the screen in exactly the two states that most need to say something.
    const int16_t right = SCREEN_W - 2;
    if (unit[0] == '\0') {
      u8g2.setFont(leaf_6x12);
      printRightAligned(right, HERO_VALUE_BASELINE - 2, value);
    } else {
      u8g2.setFont(leaf_5h);
      const int16_t unitWidth = u8g2.getStrWidth(unit);
      u8g2.setFont(leaf_10x17);
      const int16_t valueWidth = u8g2.getStrWidth(value);
      u8g2.setCursor(right - unitWidth - valueWidth, HERO_VALUE_BASELINE);
      u8g2.print(value);
      u8g2.setFont(leaf_5h);
      u8g2.setCursor(right - unitWidth, HERO_VALUE_BASELINE);
      u8g2.print(unit);
    }

    // While the pattern is still being redrawn around the glider, the figure answers "if you fly
    // the line I am drawing" rather than "where you will land".  A dotted frame says provisional
    // without spending a word on it, and disappears the moment the plan is committed.
    if (quotable && !guidance.patternCommitted) {
      const int16_t top = HERO_VALUE_BASELINE - 19;
      for (int16_t x = HERO_SPLIT_X + 2; x <= SCREEN_W - 1; x += 2) {
        u8g2.drawPixel(x, top);
        u8g2.drawPixel(x, HERO_VALUE_BASELINE + 2);
      }
      for (int16_t y = top; y <= HERO_VALUE_BASELINE + 2; y += 2) {
        u8g2.drawPixel(HERO_SPLIT_X + 2, y);
        u8g2.drawPixel(SCREEN_W - 1, y);
      }
    }
  }

  void drawHeroRow(const LandingGuidance& guidance) {
    drawHeightCell(guidance);
    drawTouchdownCell(guidance);
    u8g2.drawVLine(HERO_SPLIT_X, HERO_TOP + 2, HERO_RULE_Y - HERO_TOP - 4);
    u8g2.drawHLine(0, HERO_RULE_Y, SCREEN_W);
  }

  // ---------------------------------------------------------------- picture: plan view

  struct PlanProjection {
    int16_t cx = SCREEN_W / 2;
    int16_t cy = PICTURE_TOP + 14;
    float scale = 0.1f;  // pixels per metre
    Vec2 forward{0, 1};
    Vec2 right{1, 0};

    void toScreen(const Vec2& world, int16_t& x, int16_t& y) const {
      const float f = world.x * forward.x + world.y * forward.y;
      const float r = world.x * right.x + world.y * right.y;
      x = static_cast<int16_t>(lroundf(cx + r * scale));
      y = static_cast<int16_t>(lroundf(cy - f * scale));
    }
  };

  // The map is approach-up: the final leg always points at the top of the screen and stays
  // there.  A map that rotates under you during a circuit is unreadable at 100 m -- and because
  // the approach is into wind by construction, the wind is always blowing down the screen, which
  // is why there is no wind arrow cluttering the picture.
  //
  // The base and final legs are fixed lengths, so the scale is very nearly constant and the
  // picture is the same picture every flight.  The glider is included in the fit -- its entry leg
  // is part of the drawn plan now -- but only out to a margin, because letting a glider a
  // kilometre out set the scale would shrink the two legs that matter to a few pixels just when
  // the pilot most wants to read them.  Beyond the margin it clamps to the edge of the picture.
  constexpr float VIEW_MARGIN_M = 120.0f;

  PlanProjection buildProjection(const LandingGuidance& guidance) {
    PlanProjection projection;
    projection.forward = guidance.circuit.finalDir;
    projection.right = Vec2{guidance.circuit.finalDir.y, -guidance.circuit.finalDir.x};

    const Vec2 legs[3] = {guidance.circuit.baseEntry, guidance.circuit.finalEntry, Vec2{0, 0}};

    float rMin = 0;
    float rMax = 0;
    float fMin = 0;
    float fMax = 0;
    for (uint8_t i = 0; i < 3; i++) {
      const float f = dot(legs[i], projection.forward);
      const float r = dot(legs[i], projection.right);
      if (r < rMin) rMin = r;
      if (r > rMax) rMax = r;
      if (f < fMin) fMin = f;
      if (f > fMax) fMax = f;
    }

    {
      const float f = dot(guidance.positionM, projection.forward);
      const float r = dot(guidance.positionM, projection.right);
      if (r < rMin) rMin = fmaxf(r, rMin - VIEW_MARGIN_M);
      if (r > rMax) rMax = fminf(r, rMax + VIEW_MARGIN_M);
      if (f < fMin) fMin = fmaxf(f, fMin - VIEW_MARGIN_M);
      if (f > fMax) fMax = fminf(f, fMax + VIEW_MARGIN_M);
    }

    const float widthM = fmaxf(rMax - rMin, 1.0f);
    const float heightM = fmaxf(fMax - fMin, 1.0f);
    const float widthPx = SCREEN_W - 16.0f;
    const float heightPx = PICTURE_BOTTOM - MAP_TOP - 6.0f - TARGET_RADIUS;

    projection.scale = fmaxf(0.01f, fminf(fminf(widthPx / widthM, heightPx / heightM), 0.6f));

    // Centre the drawn area horizontally, and anchor it so the furthest-ahead point sits just
    // below the top of the picture.  The landing point is not pinned to the middle of the screen;
    // what has to stay fixed is that up is always the approach direction.
    projection.cx = static_cast<int16_t>(SCREEN_W / 2.0f - (rMin + rMax) * 0.5f * projection.scale);
    projection.cy = static_cast<int16_t>(MAP_TOP + TARGET_RADIUS + 1 + fMax * projection.scale);
    return projection;
  }

  // The nose of the glider glyph, and so also the margin the glider has to be held away from the
  // edge of the picture: u8g2 coordinates are unsigned, and a nose drawn at x = -1 wraps to about
  // 65535 and paints a line clear across the display.
  constexpr uint8_t GLIDER_NOSE_PX = 6;
  constexpr int16_t GLIDER_MARGIN = 7;  // 1.06 * nose, its reach on the diagonals

  void clampToPicture(int16_t& x, int16_t& y) {
    if (x < GLIDER_MARGIN) x = GLIDER_MARGIN;
    if (x > SCREEN_W - 1 - GLIDER_MARGIN) x = SCREEN_W - 1 - GLIDER_MARGIN;
    if (y < MAP_TOP + GLIDER_MARGIN) y = MAP_TOP + GLIDER_MARGIN;
    if (y > PICTURE_BOTTOM - GLIDER_MARGIN) y = PICTURE_BOTTOM - GLIDER_MARGIN;
  }

  void drawGliderTriangle(int16_t x, int16_t y, float screenHeadingRad) {
    display_gliderPointer(x, y, screenHeadingRad, GLIDER_NOSE_PX);
  }

  // The plan, drawn as the solver costed it: from the glider to the point where it joins the
  // path, then whatever is left of base and final.  Drawing anything else -- a downwind leg out
  // in a field, a corner already flown past -- is how the picture and the number end up telling
  // the pilot two different stories.
  void drawCircuitPath(const LandingGuidance& guidance, const PlanProjection& projection) {
    int16_t gx, gy, jx, jy, fx, fy, lx, ly;
    projection.toScreen(guidance.positionM, gx, gy);
    projection.toScreen(guidance.joinPointM, jx, jy);
    projection.toScreen(guidance.circuit.finalEntry, fx, fy);
    projection.toScreen(Vec2{0, 0}, lx, ly);
    // An off-map glider is pinned to the edge, so the entry leg still shows which way it runs
    // and the dashing never has to walk hundreds of pixels off screen to get there.
    clampToPicture(gx, gy);

    // Dashed, because it is a plan rather than a track already flown.
    const auto dashedLine = [](int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
      const int16_t steps = static_cast<int16_t>(
          fmaxf(fabsf(static_cast<float>(x1 - x0)), fabsf(static_cast<float>(y1 - y0))));
      if (steps <= 0) return;
      for (int16_t i = 0; i <= steps; i++) {
        if (((i / 3) & 1) != 0) continue;
        const int16_t px = x0 + (x1 - x0) * i / steps;
        const int16_t py = y0 + (y1 - y0) * i / steps;
        u8g2.drawPixel(px, py);
      }
    };

    dashedLine(gx, gy, jx, jy);
    if (guidance.joinOnBase) dashedLine(jx, jy, fx, fy);
    dashedLine(fx, fy, lx, ly);
  }

  // Diameters, not radii, and all three odd on purpose.  drawCircleD centres an odd diameter on
  // the pixel and an even one on the corner between pixels, so mixing parities in one bullseye
  // puts the outer ring half a pixel up and left of the inner two and the rings stop looking
  // concentric.
  constexpr uint8_t TARGET_DOT_D = 3;
  constexpr uint8_t TARGET_MID_D = 7;
  constexpr uint8_t TARGET_OUTER_D = 13;

  void drawLandingTarget(int16_t x, int16_t y) {
    drawDiscD(x, y, TARGET_DOT_D);
    drawCircleD(x, y, TARGET_MID_D);
    drawCircleD(x, y, TARGET_OUTER_D);
  }

  // Circles still to fly, drawn into the picture rather than on a screen of its own.  The count
  // is already spelled out in the command band; what the picture adds is *where* you are while
  // you fly them, which is the thing a separate stack-of-ellipses view could never show.
  void drawCircleBadge(const LandingGuidance& guidance) {
    // The circle detector keeps reporting "circling" for the rest of the flight once it has seen
    // one, so the state has to be the gate here: established on a leg, the count is meaningless
    // and a stale "0" beside the glider is worse than nothing.
    if (guidance.state != AssistState::Armed && guidance.state != AssistState::Suspended) return;
    if (!guidance.circling || guidance.lossPerCircleM <= 1.0f) return;

    // Three quarters of a ring with an arrowhead flying off the open end: the same shape as a
    // refresh arrow, and readable at eleven pixels because the gap is what makes it a turn rather
    // than an O.  A closed ring with a head stuck on it just looks like a ring with a lump.
    constexpr int16_t CX = 12;
    constexpr int16_t CY = PICTURE_BOTTOM - 11;
    constexpr int16_t RADIUS = 7;

    const bool turningLeft = guidance.circuit.leftCircuit;
    const uint8_t quadrants =
        turningLeft ? (U8G2_DRAW_UPPER_RIGHT | U8G2_DRAW_LOWER_RIGHT | U8G2_DRAW_LOWER_LEFT)
                    : (U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_LOWER_LEFT | U8G2_DRAW_LOWER_RIGHT);
    u8g2.drawCircle(CX, CY, RADIUS, quadrants);

    // The head goes at twelve o'clock, where the arc stops, pointing into the gap -- which is the
    // direction the glider is travelling at that point of the turn.
    //
    // Drawn row by row rather than with drawTriangle.  A head this small is three pixels wide and
    // five tall, and a scanline fill of a triangle that thin drops the taper: what came out was a
    // horizontal bar with a nub on it, which is why the badge kept reading as a letter with an
    // accent instead of as an arrow.
    const int16_t top = CY - RADIUS - 2;
    for (int16_t row = 0; row < 5; row++) {
      const int16_t reach = row < 3 ? row : 4 - row;  // 0,1,2,1,0: a solid wedge, tip outermost
      const int16_t x = turningLeft ? CX - reach : CX;
      u8g2.drawHLine(x, top + row, reach + 1);
    }

    char buffer[4];
    snprintf(buffer, sizeof(buffer), "%u", guidance.circlesRemaining);
    u8g2.setFont(leaf_6x12);
    u8g2.setCursor(CX + RADIUS + 3, CY + 4);
    u8g2.print(buffer);
  }

  // How far long or short, as a picture.  The number in the hero row carries the magnitude, but
  // a figure has to be read; a marker sliding along a scale is seen.  On approach that difference
  // is the whole point -- the pilot is looking outside, and the glance at the screen is worth
  // about half a second.
  //
  // Centre is the target, right is long, and the hatched block is the confidence band: when the
  // marker sits inside it, the assistant is saying the difference is smaller than what it knows.
  void drawTouchdownBar(const LandingGuidance& guidance) {
    const int16_t half = (SCREEN_W - 4) / 2;
    u8g2.drawFrame(2, BAR_Y, SCREEN_W - 4, BAR_H);

    // The empty frame and its centre tick stay put when the projection is not worth quoting, so
    // the layout never moves; only the marker and its band go away.
    if (!guidance.solutionValid || !guidance.touchdownUsable) {
      u8g2.drawVLine(2 + half, BAR_Y - 1, BAR_H + 2);
      return;
    }

    const auto toBarX = [&](float metres) {
      const float clamped = landing::clampf(metres, -BAR_FULL_SCALE_M, BAR_FULL_SCALE_M);
      return static_cast<int16_t>(lroundf(2 + half + clamped / BAR_FULL_SCALE_M * (half - 3)));
    };

    const int16_t bandLeft = toBarX(guidance.touchdownErrorM - guidance.touchdownBandM);
    const int16_t bandRight = toBarX(guidance.touchdownErrorM + guidance.touchdownBandM);
    for (int16_t x = bandLeft; x <= bandRight; x += 2) {
      u8g2.drawVLine(x, BAR_Y + 1, BAR_H - 2);
    }

    u8g2.drawVLine(2 + half, BAR_Y - 1, BAR_H + 2);

    // Off the end of the scale the marker would sit against the frame and read as "just off
    // target", which is the opposite of what it means.  There it becomes an arrow pointing off
    // the end instead -- and only the arrow, because a block and an arrow on the same three
    // pixels is a blob.
    if (fabsf(guidance.touchdownErrorM) > BAR_FULL_SCALE_M) {
      const bool longSide = guidance.touchdownErrorM > 0;
      const int16_t tipX = longSide ? SCREEN_W - 3 : 2;
      const int16_t backX = longSide ? SCREEN_W - 9 : 8;
      const int16_t midY = BAR_Y + BAR_H / 2;
      u8g2.drawTriangle(tipX, midY, backX, BAR_Y, backX, BAR_Y + BAR_H - 1);
      return;
    }

    const int16_t markerX = toBarX(guidance.touchdownErrorM);
    u8g2.drawBox(markerX - 1, BAR_Y - 1, 3, BAR_H + 2);
  }

  void drawPlanView(const LandingGuidance& guidance) {
    const PlanProjection projection = buildProjection(guidance);

    drawCircuitPath(guidance, projection);

    int16_t lx, ly;
    projection.toScreen(Vec2{0, 0}, lx, ly);
    drawLandingTarget(lx, ly);

    // Glider, drawn pointing along its ground track relative to the approach direction.  Clamped
    // to the edge when it is still outside the mapped area.
    int16_t px, py;
    projection.toScreen(guidance.positionM, px, py);
    clampToPicture(px, py);
    const float approachBearing = bearingOf(guidance.circuit.finalDir);
    drawGliderTriangle(px, py, landing::wrapAngle(guidance.trackRad - approachBearing));

    drawCircleBadge(guidance);
  }

  // ---------------------------------------------------------------- picture: overlays

  // Wind, drawn rather than spelled out.  The map is approach-up, so an arrow in the corner
  // showing which way the air is moving across it answers the question the pilot actually has --
  // "is this approach into wind?" -- at a glance, in a way a bearing in degrees never does.
  // Both strip items are drawn over the map and clear their own background first.  The map is
  // fitted below the strip, but the landing target's outer ring is nineteen pixels of circle
  // around a point that is often at the very top of it, so "below" is not something the fit can
  // promise on its own.
  void clearStrip(int16_t x0, int16_t x1) {
    u8g2.setDrawColor(0);
    u8g2.drawBox(x0, PICTURE_TOP, x1 - x0 + 1, MAP_TOP - PICTURE_TOP - 1);
    u8g2.setDrawColor(1);
  }

  void drawWindCorner(const LandingGuidance& guidance) {
    // Far enough in from the edge that the arrow keeps both its ends when it points across the
    // screen, which is what it does whenever the approach is not into wind.
    constexpr int16_t CX = 86;
    const int16_t cy = PICTURE_TOP + 7;
    clearStrip(70, SCREEN_W - 1);

    if (!guidance.windValid) {
      u8g2.setFont(leaf_5h);
      printRightAligned(SCREEN_W - 1, cy + 3, "W--");
      return;
    }

    // Wind blows toward the reciprocal of the direction it comes from, and the picture is turned
    // so the approach points up the screen.
    const float screenRad =
        landing::wrapAngle(guidance.windFromRad + PI - bearingOf(guidance.circuit.finalDir));
    const float s = sinf(screenRad);
    const float c = cosf(screenRad);
    const auto point = [&](float fx, float fy, int16_t& ox, int16_t& oy) {
      ox = static_cast<int16_t>(lroundf(CX + fx * c + fy * s));
      oy = static_cast<int16_t>(lroundf(cy + fx * s - fy * c));
    };

    int16_t tailX, tailY, tipX, tipY, leftX, leftY, rightX, rightY;
    point(0, -6, tailX, tailY);
    point(0, 6, tipX, tipY);
    point(-3, 1, leftX, leftY);
    point(3, 1, rightX, rightY);
    u8g2.drawLine(tailX, tailY, tipX, tipY);
    u8g2.drawTriangle(tipX, tipY, leftX, leftY, rightX, rightY);

    char buffer[8];
    const float speed =
        settings.units_speed ? guidance.windSpeedMps * 2.23694f : guidance.windSpeedMps * 3.6f;
    snprintf(buffer, sizeof(buffer), "%d", static_cast<int>(roundf(speed)));
    u8g2.setFont(leaf_5h);
    printRightAligned(CX - 7, PICTURE_TOP + 10, buffer);
  }

  // Which way the picture is pointing.  The map is approach-up, so without this it has no
  // reference at all: the pattern rotates under the glider whenever the wind backs, the circuit
  // side changes or the plan is re-drawn, and nothing on the screen says that it has.
  //
  // The approach bearing, rather than a north arrow, and for two reasons.  It is the direction
  // the glider is about to land in, which is a thing worth reading on its own -- a north arrow
  // only lets the pilot work it out.  And a second arrow in a strip that already has a wind arrow
  // in it is a legend the page cannot afford to explain.
  void drawApproachTag(const LandingGuidance& guidance) {
    clearStrip(36, 69);

    int16_t degrees =
        static_cast<int16_t>(lroundf(bearingOf(guidance.circuit.finalDir) * 180.0f / PI));
    while (degrees < 0) degrees += 360;
    while (degrees >= 360) degrees -= 360;

    static const char* const POINTS[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    char buffer[10];
    snprintf(buffer, sizeof(buffer), "%s%d", POINTS[((degrees + 23) / 45) % 8], degrees);

    u8g2.setFont(leaf_5h);
    const int16_t width = u8g2.getStrWidth(buffer);
    u8g2.setCursor(52 - width / 2, PICTURE_TOP + 10);
    u8g2.print(buffer);
  }

  // What the assistant thinks is happening, in the corner of the picture it describes.
  void drawPhaseTag() {
    clearStrip(0, 34);
    u8g2.setFont(leaf_5h);
    u8g2.setCursor(1, PICTURE_TOP + 10);
    u8g2.print(landingAssist.stateText());
  }

  // ---------------------------------------------------------------- zone: which field

  void drawFootRow(const LandingGuidance& guidance) {
    u8g2.drawHLine(0, FOOT_RULE_Y, SCREEN_W);

    char buffer[12];
    if (settings.units_distance) {
      snprintf(buffer, sizeof(buffer), "%dft",
               static_cast<int>(roundf(guidance.distanceToLzM * FEET_PER_METER)));
    } else {
      snprintf(buffer, sizeof(buffer), "%dm", static_cast<int>(roundf(guidance.distanceToLzM)));
    }
    u8g2.setFont(leaf_6x10);
    u8g2.setCursor(1, FOOT_BASELINE);
    u8g2.print(buffer);

    if (guidance.planName != nullptr && guidance.planName[0] != '\0') {
      u8g2.setFont(leaf_5x8);
      printRightAligned(SCREEN_W - 1, FOOT_BASELINE, guidance.planName);
    }
  }

  // ---------------------------------------------------------------- no-plan fallback

  void drawNoPlan() {
    u8g2.setFont(leaf_6x12);
    printCentered(96, "NO LZ SET");
    u8g2.setFont(leaf_5x8);
    printCentered(114, "Use Flight menu");
    printCentered(126, "> Set LZ Here");
  }

  void landingPageCursorMove(Button button) {
    if (button == Button::UP) {
      landingPageCursor--;
      if (landingPageCursor < 0) landingPageCursor = LANDING_CURSOR_MAX;
    }
    if (button == Button::DOWN) {
      landingPageCursor++;
      if (landingPageCursor > LANDING_CURSOR_MAX) landingPageCursor = 0;
    }
    speaker.playSound(landingPageCursor == cursor_landingPage_none ? fx::doubleClick : fx::click);
  }

}  // namespace

void landingPage_draw(void) {
  if (landingPageCursor != cursor_landingPage_none &&
      landingPageCursorTimeCount++ >= LANDING_CURSOR_TIMEOUT) {
    landingPageCursor = cursor_landingPage_none;
    landingPageCursorTimeCount = 0;
  }

  const LandingGuidance& guidance = landingAssist.guidance();

  u8g2.firstPage();
  do {
    display_headerAndFooter(landingPageCursor == cursor_landingPage_timer, false);

    if (!guidance.hasPlan) {
      drawNoPlan();
      continue;
    }

    drawCommandBand(guidance);
    drawHeroRow(guidance);

    // One picture, in every state.  It carries where you are, where the approach runs, where the
    // wind is, how many circles are left and where you are going to touch down -- which is the
    // whole of what the assistant knows, and none of it depends on having recognised a leg.
    drawPlanView(guidance);
    drawWindCorner(guidance);
    drawApproachTag(guidance);
    drawPhaseTag();

    drawFootRow(guidance);
    drawTouchdownBar(guidance);

    if (landingPageCursor == cursor_landingPage_assist) {
      display_selectionBox(0, BAND_Y - 1, SCREEN_W, BAND_H + 2, 0);
    }
  } while (u8g2.nextPage());
}

void landingPage_button(Button button, ButtonEvent state, uint8_t count) {
  landingPageCursorTimeCount = 0;

  switch (landingPageCursor) {
    case cursor_landingPage_none:
      switch (button) {
        case Button::UP:
        case Button::DOWN:
          if (state == ButtonEvent::CLICKED) landingPageCursorMove(button);
          break;
        case Button::RIGHT:
          if (state == ButtonEvent::CLICKED) {
            display.turnPage(PageAction::Next);
            speaker.playSound(fx::increase);
          }
          break;
        case Button::LEFT:
          if (state == ButtonEvent::CLICKED) {
            display.turnPage(PageAction::Prev);
            speaker.playSound(fx::decrease);
          }
          break;
        case Button::CENTER:
          if (state == ButtonEvent::INCREMENTED && count == 2) {
            power.shutdown();
            return;
          }
          break;
        default:
          break;
      }
      break;

    case cursor_landingPage_assist:
      switch (button) {
        case Button::UP:
        case Button::DOWN:
          if (state == ButtonEvent::CLICKED) landingPageCursorMove(button);
          break;
        case Button::CENTER:
          if (state == ButtonEvent::CLICKED) {
            // A disarm is sticky for the rest of the flight: a pilot scratching low over the
            // field has already said they are not landing by staying up.
            if (landingAssist.disarmedByPilot()) {
              landingAssist.armManually();
              speaker.playSound(fx::enter);
            } else {
              landingAssist.disarm();
              speaker.playSound(fx::cancel);
            }
            landingPageCursor = cursor_landingPage_none;
          }
          break;
        default:
          break;
      }
      break;

    case cursor_landingPage_timer:
      switch (button) {
        case Button::UP:
        case Button::DOWN:
          if (state == ButtonEvent::CLICKED) landingPageCursorMove(button);
          break;
        case Button::CENTER:
          if (state == ButtonEvent::CLICKED && !flightTimer_isRunning()) {
            flightTimer_start();
            landingPageCursor = cursor_landingPage_none;
          } else if (state == ButtonEvent::HELD && flightTimer_isRunning()) {
            buttons.consumeButton();
            flightTimer_stop();
            landingPageCursor = cursor_landingPage_none;
          }
          break;
        default:
          break;
      }
      break;
  }
  display.update();
}
