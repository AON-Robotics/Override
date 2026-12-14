#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include "../../../../../include/aon/constants.hpp"
#include "aon/tools/gui/ui/gui-layout.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace aon {
// ============================================================================
// Field Mapper — color constants
// ============================================================================

static constexpr uint32_t COLOR_BG            = 0x0C1510;
static constexpr uint32_t COLOR_PANEL         = 0x192A1E;
static constexpr uint32_t COLOR_TEXT          = 0xF0F4E6;
static constexpr uint32_t COLOR_ACCENT        = 0xC5ED78;
static constexpr uint32_t COLOR_MEASURE       = 0xEFBD6A;
static constexpr uint32_t COLOR_DANGER        = 0xD97777;
static constexpr uint32_t COLOR_FIELD_BG      = 0x142017; // field background
static constexpr uint32_t COLOR_GRID          = 0x2C4030; // tile grid lines
static constexpr uint32_t COLOR_ORIGIN        = 0x36503A; // field origin cross / border
static constexpr uint32_t COLOR_LABEL_DIM     = 0x819783; // placeholder / no-data text
static constexpr uint32_t COLOR_LABEL_HINT    = 0x9AAE9A; // units and labels

// ============================================================================
// Field Mapper — layout constants
// ============================================================================

// Keep the field square and reserve the right panel for pose cards and measurements.
static constexpr int  FIELDX1    = 12;
static constexpr int  FIELDY1    = 44;
static constexpr int  FSIZE      = 184;
static constexpr int  FIELDX2    = FIELDX1  + FSIZE;
static constexpr int  FIELDY2    = FIELDY1  + FSIZE;

// Data panel sits to the right of the field view
static constexpr int  displayX     = FIELDX2 + 18;
static constexpr int  displayW     = BRAIN_SCREEN_WIDTH - displayX - 12;
static constexpr int  BUTTON_GAP   = 8;

static const ui::Button mapBack{10, 7, 84, 37, "BACK",
    static_cast<pros::Color>(COLOR_PANEL), static_cast<pros::Color>(COLOR_TEXT)};
static const ui::Button mapClear{390, 7, 470, 37, "CLEAR",
    static_cast<pros::Color>(COLOR_BG), static_cast<pros::Color>(COLOR_DANGER)};

static void drawMapButton(const ui::Button& button, uint32_t border) {
  button.draw(pros::E_TEXT_SMALL);
  pros::screen::set_pen(border);
  pros::screen::draw_rect(button.x1, button.y1, button.x2, button.y2);
}

// Half-field size in inches (6 tiles × TILE_WIDTH / 2)
static constexpr double FIELD_HALF = 6.0 * TILE_WIDTH / 2.0; // ≈ 70.866 in

// ── Coordinate helpers ──────────────────────────────────────────────────────

static int fieldToScreenX(double x) {
  return FIELDX1 + static_cast<int>(std::clamp(x / (2.0 * FIELD_HALF) + 0.5, 0.0, 1.0) * FSIZE);
}

static int fieldToScreenY(double y) {
  // y increases upward on field, downward on screen → flip
  return FIELDY2 - static_cast<int>(std::clamp(y / (2.0 * FIELD_HALF) + 0.5, 0.0, 1.0) * FSIZE);
}

// ── Arc computation ──────────────────────────────────────────────────────────

static void computeArc(const Pose* buf, int start, int end,
                       GuiDebug::ArcResult& out) {
  out = {};
  if (start < 0 || end <= start) return;

  // Arc length = sum of segment distances
  double arcLen = 0.0;
  for (int i = start + 1; i <= end; ++i) {
    double dx = buf[i].x - buf[i - 1].x;
    double dy = buf[i].y - buf[i - 1].y;
    arcLen += std::sqrt(dx * dx + dy * dy);
  }

  // Chord from start to end points
  double cx = buf[end].x - buf[start].x;
  double cy = buf[end].y - buf[start].y;
  double chord = std::sqrt(cx * cx + cy * cy);

  // Pose headings are degrees; use the shortest arc before converting to radians.
  const double dDeg = std::fabs(std::remainder(
      buf[end].theta - buf[start].theta, 360.0));
  const double dTheta = dDeg * (M_PI / 180.0);

  // Radius from arc-length / angle (circular arc assumption)
  double radius = 0.0;
  if (std::fabs(dTheta) > 0.01) {  // > ~0.57° before assuming straight
    radius = arcLen / std::fabs(dTheta);
  }

  out.arcLength    = arcLen;
  out.chordLength  = chord;
  out.deltaHeading = dDeg;
  out.radius       = radius;
  out.innerRadius  = (radius > 0.01) ? radius - (DRIVE_WIDTH / 2.0) : 0.0;
  out.outerRadius  = (radius > 0.01) ? radius + (DRIVE_WIDTH / 2.0) : 0.0;
  out.valid        = true;
}

// ============================================================================
// DISPLAY FUNCTIONS
// ============================================================================

void GuiDebug::DisplayFieldMapper() {
  const bool entry = beginDiagnosticDraw(FieldMapper);
  captureMapSnapshot();
  const bool full = entry || drawnMapReset != mapSnapshot.reset || drawnMapMode != mapMode;
  const bool buttonsChanged = full || drawnMapStart != mapStartSerial || drawnMapEnd != mapEndSerial ||
      drawnArcMeasured != arcMeasured || drawnMarkExpired != mapMarkExpired;
  const bool changed = full || drawnMapRevision != mapSnapshot.revision || buttonsChanged;
  if (full) {
    pros::screen::set_eraser(COLOR_BG);
    pros::screen::erase();
    pros::screen::set_eraser(COLOR_ACCENT);
    pros::screen::erase_rect(0, 0, BRAIN_SCREEN_WIDTH - 1, 1);
    drawMapButton(mapBack, COLOR_ORIGIN);
    drawMapButton(mapClear, COLOR_DANGER);
    pros::screen::set_eraser(COLOR_BG);
    pros::screen::set_pen(COLOR_TEXT);
    pros::screen::print(pros::E_TEXT_MEDIUM, 104, 8, "FIELD MAP");
    pros::screen::set_pen(COLOR_ACCENT);
    pros::screen::print(pros::E_TEXT_SMALL, 230, 10, "AON");
    pros::screen::set_pen(COLOR_ORIGIN);
    pros::screen::draw_rect(282, 7, 378, 37);
  }

  // Reserve enough header space for UNAVAILABLE and large timing counters.
  const auto& state = mapSnapshot.state;
  const auto age = pros::millis() - state.timeMs;
  const char* status = sampleStatusLabel(state, mapSchedule.period, age);
  const bool live = std::strcmp(status, "LIVE") == 0;
  const auto statusColor = live ? COLOR_ACCENT :
      state.status == SampleStatus::Invalid || state.status == SampleStatus::Unavailable ? COLOR_DANGER : COLOR_MEASURE;
  char detail[48];
  if (state.hasSample) std::snprintf(detail, sizeof(detail), "%lums M%lu O%lu",
      static_cast<unsigned long>(age), static_cast<unsigned long>(state.missed), static_cast<unsigned long>(state.overruns));
  else std::snprintf(detail, sizeof(detail), "M%lu O%lu",
      static_cast<unsigned long>(state.missed), static_cast<unsigned long>(state.overruns));
  if (std::strlen(detail) > 21) {
    if (state.hasSample) std::snprintf(detail, sizeof(detail), "%.1gs M%.1g O%.1g",
        age / 1000.0, double(state.missed), double(state.overruns));
    else std::snprintf(detail, sizeof(detail), "M%.1g O%.1g", double(state.missed), double(state.overruns));
  }
  pros::screen::set_eraser(COLOR_BG);
  pros::screen::erase_rect(104, 26, 278, 38);
  pros::screen::set_pen(COLOR_LABEL_HINT);
  pros::screen::print(pros::E_TEXT_SMALL, 104, 26, "%s", detail);
  pros::screen::set_eraser(COLOR_PANEL);
  pros::screen::erase_rect(283, 8, 377, 36);
  pros::screen::set_pen(statusColor);
  if (live) pros::screen::fill_circle(302, 22, 3);
  pros::screen::print(pros::E_TEXT_SMALL, 282 + (96 - int(std::strlen(status)) * 8) / 2, 16, "%s", status);
  if (!changed) return;

  drawnMapRevision = mapSnapshot.revision;
  drawnMapReset = mapSnapshot.reset;
  drawnMapMode = mapMode;
  drawnMapStart = mapStartSerial; drawnMapEnd = mapEndSerial;
  drawnArcMeasured = arcMeasured; drawnMarkExpired = mapMarkExpired;
  const auto& points = mapSnapshot.points;
  const int count = mapSnapshot.count;
  const double totalDist = mapSnapshot.totalDist;
  char buf[40];
  auto formatValue = [&](double value, int decimals, int width) {
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, value);
    if (std::strlen(buf) > static_cast<unsigned>(width)) std::snprintf(buf, sizeof(buf), "%.2g", value);
    if (std::strlen(buf) > static_cast<unsigned>(width)) std::snprintf(buf, sizeof(buf), "%.1g", value);
    return buf;
  };

  // Outer border
  pros::screen::set_eraser(COLOR_ORIGIN);
  pros::screen::erase_rect(FIELDX1 - 1, FIELDY1 - 1, FIELDX2 + 1, FIELDY2 + 1);
  // Field background
  pros::screen::set_eraser(COLOR_FIELD_BG);
  pros::screen::erase_rect(FIELDX1, FIELDY1, FIELDX2, FIELDY2);

  // Tile grid (6 tiles → 7 lines in each direction)
  pros::screen::set_pen(COLOR_GRID);
  for (int i = 0; i <= 6; ++i) {
    int px = FIELDX1 + i * FSIZE / 6;
    int py = FIELDY1 + i * FSIZE / 6;
    pros::screen::draw_line(px, FIELDY1, px, FIELDY2);
    pros::screen::draw_line(FIELDX1, py, FIELDX2, py);
  }

  // Field origin cross (faint)
  pros::screen::set_pen(COLOR_ORIGIN);
  int ox = fieldToScreenX(0.0);
  int oy = fieldToScreenY(0.0);
  pros::screen::draw_line(ox - 5, oy, ox + 5, oy);
  pros::screen::draw_line(ox, oy - 5, ox, oy + 5);

  // Path trace
  if (count > 1) {
    // Draw arc segment (between arcStartIndex and end) highlighted in yellow
    for (int i = 1; i < count; ++i) {
      if (mapSnapshot.meta[i-1].segment != mapSnapshot.meta[i].segment) continue;
      int x0 = fieldToScreenX(points[i - 1].x);
      int y0 = fieldToScreenY(points[i - 1].y);
      int x1 = fieldToScreenX(points[i].x);
      int y1 = fieldToScreenY(points[i].y);

      bool inArc = (arcStartIndex >= 0 && i > arcStartIndex);
      pros::screen::set_pen(inArc ? COLOR_MEASURE : COLOR_ACCENT);
      pros::screen::draw_line(x0, y0, x1, y1);
    }

    // Arc start marker (green dot)
    if (arcStartIndex >= 0 && arcStartIndex < count) {
      int ax = fieldToScreenX(points[arcStartIndex].x);
      int ay = fieldToScreenY(points[arcStartIndex].y);
      pros::screen::set_pen(COLOR_ACCENT);
      pros::screen::draw_pixel(ax, ay);
      pros::screen::draw_pixel(ax + 1, ay);
      pros::screen::draw_pixel(ax, ay + 1);
      pros::screen::draw_pixel(ax + 1, ay + 1);
    }
  }

  // Robot position + heading arrow (most recent point)
  if (count > 0) {
    const auto& cur = points[count - 1];
    int rx = fieldToScreenX(cur.x);
    int ry = fieldToScreenY(cur.y);

    // Heading arrow: theta=0 points in +y direction on field → upward on screen
    // +y on field = -y on screen; +x on field = +x on screen
    const int arrowLen = 10;
    int arrowTipX = std::clamp(rx + static_cast<int>(std::sin(cur.theta) * arrowLen), FIELDX1, FIELDX2);
    int arrowTipY = std::clamp(ry - static_cast<int>(std::cos(cur.theta) * arrowLen), FIELDY1, FIELDY2);

    pros::screen::set_pen(COLOR_TEXT);
    pros::screen::draw_line(rx, ry, arrowTipX, arrowTipY);
    // Dot at robot center
    pros::screen::draw_pixel(rx, ry);
    pros::screen::draw_pixel(rx + 1, ry);
    pros::screen::draw_pixel(rx, ry + 1);
    pros::screen::draw_pixel(rx + 1, ry + 1);
  }

  const double poseValues[] = {count ? points[count - 1].x : 0.0,
      count ? points[count - 1].y : 0.0,
      count ? points[count - 1].theta * (180.0 / M_PI) : 0.0, totalDist};
  const char* poseLabels[] = {"X / in", "Y / in", "H / deg", "D / in"};
  for (int i = 0; i < 4; ++i) {
    const int x = displayX + (i % 2) * 131, y = FIELDY1 + (i / 2) * 40;
    pros::screen::set_eraser(COLOR_PANEL);
    if (full) {
      pros::screen::erase_rect(x, y, x + 123, y + 35);
      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, x + 8, y + 2, "%s", poseLabels[i]);
    }
    pros::screen::erase_rect(x + 8, y + 15, x + 115, y + 34);
    pros::screen::set_pen(COLOR_TEXT);
    pros::screen::print(pros::E_TEXT_MEDIUM, x + 8, y + 15, "%s",
        count || i == 3 ? formatValue(poseValues[i], i == 2 ? 1 : 2, 8) : "--");
  }

  // Marked measurements stay unchanged until another mark, mode or reset.
  if (!buttonsChanged) return;
  const int dx = displayX;
  int dy = 125;
  const int rowH = 18;
  pros::screen::set_eraser(COLOR_BG);
  if (!full) pros::screen::erase_rect(dx, dy, dx + displayW, 199);
  pros::screen::set_pen(COLOR_ORIGIN);
  pros::screen::draw_line(dx, 142, dx + displayW, 142);
  if (mapMode == MapMode::DISPLACEMENT) {
    pros::screen::set_pen(COLOR_ACCENT);
    pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "DISPLACE / in, deg");
    dy += 23;

    if (mapMeasurementContinuous(arcStartIndex, dispEndIndex)) {
      const auto& startPose = points[arcStartIndex];
      const auto& endPose   = points[dispEndIndex];
      double deltaX     = endPose.x - startPose.x;
      double deltaY     = endPose.y - startPose.y;
      double deltaTheta = endPose.theta - startPose.theta;
      while (deltaTheta >  M_PI) deltaTheta -= 2.0 * M_PI;
      while (deltaTheta < -M_PI) deltaTheta += 2.0 * M_PI;
      double distance = std::sqrt(deltaX * deltaX + deltaY * deltaY);

      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "X:");
      pros::screen::set_pen(COLOR_ACCENT);
      formatValue(deltaX, 2, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 16, dy, "%s", buf);
      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 130, dy, "Hdg:");
      pros::screen::set_pen(COLOR_ACCENT);
      formatValue(deltaTheta * (180.0 / M_PI), 1, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 166, dy, "%s", buf);
      dy += rowH;

      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "Y:");
      pros::screen::set_pen(COLOR_ACCENT);
      formatValue(deltaY, 2, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 16, dy, "%s", buf);
      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 130, dy, "Hyp:");
      pros::screen::set_pen(COLOR_ACCENT);
      formatValue(distance, 2, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 166, dy, "%s", buf);
      dy += rowH;

    } else if (arcStartIndex >= 0) {
      pros::screen::set_pen(COLOR_LABEL_DIM);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "-- mark end --");
    } else {
      pros::screen::set_pen(COLOR_LABEL_DIM);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, mapMarkExpired ? "-- mark expired --" : "-- mark start --");
    }
  } else if (mapMode == MapMode::ARC) {
    if (arcMeasured && arcResult.valid) {
      pros::screen::set_pen(COLOR_MEASURE);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "ARC / in, deg");
      dy += 23;

      // Radius + ΔHdg on the same row
      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "Radius:");
      pros::screen::set_pen(COLOR_MEASURE);
      if (arcResult.radius > 0.01) {
        formatValue(arcResult.radius, 2, 8);
      } else {
        snprintf(buf, sizeof(buf), "straight");
      }
      pros::screen::print(pros::E_TEXT_SMALL, dx + 60, dy, "%s", buf);
      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 130, dy, "Hdg:");
      pros::screen::set_pen(COLOR_MEASURE);
      formatValue(arcResult.deltaHeading, 1, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 166, dy, "%s", buf);
      dy += rowH;

      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "ArcLen:");
      pros::screen::set_pen(COLOR_MEASURE);
      formatValue(arcResult.arcLength, 2, 8);//Arc Length
      pros::screen::print(pros::E_TEXT_SMALL, dx + 60, dy, "%s", buf);
      if (arcResult.radius > 0.01) {
        pros::screen::set_pen(COLOR_LABEL_HINT);
        pros::screen::print(pros::E_TEXT_SMALL, dx + 130, dy, "In:");
        pros::screen::set_pen(COLOR_MEASURE);
        formatValue(arcResult.innerRadius, 2, 8);
        pros::screen::print(pros::E_TEXT_SMALL, dx + 166, dy, "%s", buf);
      }
      dy += rowH;

      pros::screen::set_pen(COLOR_LABEL_HINT);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "Chord:");
      pros::screen::set_pen(COLOR_MEASURE);
      formatValue(arcResult.chordLength, 2, 8);
      pros::screen::print(pros::E_TEXT_SMALL, dx + 52, dy, "%s", buf);
      if (arcResult.radius > 0.01) {
        pros::screen::set_pen(COLOR_LABEL_HINT);
        pros::screen::print(pros::E_TEXT_SMALL, dx + 130, dy, "Out:");
        pros::screen::set_pen(COLOR_MEASURE);
        formatValue(arcResult.outerRadius, 2, 8);
        pros::screen::print(pros::E_TEXT_SMALL, dx + 166, dy, "%s", buf);
      }
      dy += rowH;
    } else {
      pros::screen::set_pen(COLOR_LABEL_DIM);
      pros::screen::print(pros::E_TEXT_SMALL, dx, dy, mapMarkExpired ? "ARC: mark expired" : "ARC: --");
    }
  } else {
    // SELECT mode — prompt
    pros::screen::set_pen(COLOR_LABEL_HINT);
    pros::screen::print(pros::E_TEXT_SMALL, dx, dy, "Choose a measurement");
  }

  const int btnY1 = BRAIN_SCREEN_HEIGHT - 35, btnY2 = BRAIN_SCREEN_HEIGHT - 5;
  const int halfW = (displayW - BUTTON_GAP) / 2;
  const bool selectedStart = mapMode != MapMode::SELECT && arcStartIndex >= 0;
  const bool selectedEnd = mapMode == MapMode::DISPLACEMENT ? dispEndIndex >= 0 : arcMeasured;
  const char* startLabel = mapMode == MapMode::SELECT ? "DISPLACE" : selectedStart ? "START SET" : "MARK START";
  const char* endLabel = mapMode == MapMode::SELECT ? "ARC MEAS" :
      mapMode == MapMode::DISPLACEMENT && selectedEnd ? "END SET" : "MARK END";
  const ui::Button startButton{dx, btnY1, dx + halfW, btnY2, startLabel,
      static_cast<pros::Color>(selectedStart ? COLOR_ACCENT : COLOR_PANEL),
      static_cast<pros::Color>(selectedStart ? COLOR_BG : COLOR_TEXT)};
  const ui::Button endButton{dx + halfW + BUTTON_GAP, btnY1, dx + displayW, btnY2, endLabel,
      static_cast<pros::Color>(COLOR_PANEL), static_cast<pros::Color>(COLOR_TEXT)};
  drawMapButton(startButton, selectedStart ? COLOR_ACCENT : COLOR_ORIGIN);
  drawMapButton(endButton, selectedEnd ? COLOR_ACCENT : COLOR_ORIGIN);
  if (!selectedStart) {
    pros::screen::set_eraser(COLOR_ACCENT);
    pros::screen::erase_rect(dx, btnY1, dx + 2, btnY2);
  }
}

// ============================================================================
// TOUCH HANDLERS
// ============================================================================

void GuiDebug::HandleFieldMapperTouch() {
  const auto touch = readTouch();
  if (touch.touch_status <= 0) return;
  captureMapSnapshot();
  const auto& points = mapSnapshot.points;
  const int count = mapSnapshot.count;

  int x = touch.x;
  int y = touch.y;

  // BACK button
  {
    if (mapBack.isHit(x, y)) {
      DisplayDebugMenu();
      currentScreen = DebugMenu;

      return;
    }
  }

  // CLEAR button
  {
    if (mapClear.isHit(x, y)) {
      ClearMapPath();
      DisplayFieldMapper();

      return;
    }
  }

  // Mode / Mark buttons (bottom of data panel)
  {
    const int btnY1 = BRAIN_SCREEN_HEIGHT - 35;
    const int btnY2 = BRAIN_SCREEN_HEIGHT - 5;
    const int halfW = (displayW - BUTTON_GAP) / 2;
    const int startBtnX2 = displayX + halfW;          // right edge of start button
    const int endBtnX1   = displayX + halfW + BUTTON_GAP;       // left edge of end button
    const int endBtnX2   = displayX + displayW;  // right edge of end button

    if (x >= displayX && x <= startBtnX2 && y >= btnY1 && y <= btnY2) {
      if (mapMode == MapMode::SELECT) {
        // Enter DISPLACEMENT mode
        mapMode = MapMode::DISPLACEMENT;
        arcStartIndex = -1;
        mapStartSerial = mapEndSerial = -1;
        dispEndIndex  = -1;
      } else if (mapMode == MapMode::DISPLACEMENT) {
        // MARK START
        arcStartIndex = count - 1;
        mapMarkExpired = false;
        mapStartSerial = count ? static_cast<std::int64_t>(mapSnapshot.firstSerial + arcStartIndex) : -1;
        mapEndSerial = -1;
        dispEndIndex  = -1;
      } else if (mapMode == MapMode::ARC) {
        // MARK START
        arcStartIndex = count - 1;
        mapMarkExpired = false;
        mapStartSerial = count ? static_cast<std::int64_t>(mapSnapshot.firstSerial + arcStartIndex) : -1;
        mapEndSerial = -1;
        arcMeasured   = false;
        arcResult     = {};
      }
      DisplayFieldMapper();

      return;
    }

    if (x >= endBtnX1 && x <= endBtnX2 && y >= btnY1 && y <= btnY2) {
      if (mapMode == MapMode::SELECT) {
        // Enter ARC mode
        mapMode = MapMode::ARC;
        arcStartIndex = -1;
        mapStartSerial = mapEndSerial = -1;
        arcMeasured   = false;
        arcResult     = {};
      } else if (mapMode == MapMode::DISPLACEMENT) {
        // MARK END for displacement
        if (mapMeasurementContinuous(arcStartIndex, count - 1)) {
          dispEndIndex = count - 1;
          mapEndSerial = static_cast<std::int64_t>(mapSnapshot.firstSerial + dispEndIndex);
        }
      } else if (mapMode == MapMode::ARC) {
        // MARK END — compute arc
        if (mapMeasurementContinuous(arcStartIndex, count - 1)) {
          computeArc(points, arcStartIndex, count - 1, arcResult);
          arcMeasured = arcResult.valid;
          if (arcMeasured) mapEndSerial = static_cast<std::int64_t>(mapSnapshot.firstSerial + count - 1);
        }
      }
      DisplayFieldMapper();

      return;
    }
  }
}

}  // namespace aon
