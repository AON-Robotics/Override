#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace aon {

void GuiDebug::DisplayLiveGraph() {
  const bool entry = beginDiagnosticDraw(LiveGraph);
  captureGraphSnapshot();
  const bool full = entry || drawnGraphGeneration != graphSnapshot.generation;
  const bool changed = full || drawnGraphRevision != graphSnapshot.revision ||
      drawnGraphAutoScale != graphAutoScale || drawnGraphBounds[0] != graphMinX ||
      drawnGraphBounds[1] != graphMaxX || drawnGraphBounds[2] != graphMinY ||
      drawnGraphBounds[3] != graphMaxY;
  if (!changed) {
    pros::screen::set_eraser(0x07100D);
    pros::screen::erase_rect(125, 194, 479, 204);
    drawSampleStatus(graphSnapshot.state, graphSchedule.period, 125, 194);
    return;
  }
  const auto& points = graphSnapshot.points;
  const int count = graphSnapshot.count, writeIndex = graphSnapshot.index;
  if (graphAutoScale && count > 0) {
    graphMinX = graphMaxX = points[0].x;
    graphMinY = graphMaxY = points[0].y;
    for (int i = 1; i < count; ++i) {
      graphMinX = std::min(graphMinX, points[i].x);
      graphMaxX = std::max(graphMaxX, points[i].x);
      graphMinY = std::min(graphMinY, points[i].y);
      graphMaxY = std::max(graphMaxY, points[i].y);
    }
    const double xr = graphMaxX - graphMinX, yr = graphMaxY - graphMinY;
    const double xp = std::max(xr * 0.1, (1.0 - xr) * 0.5);
    const double yp = std::max(yr * 0.1, (1.0 - yr) * 0.5);
    graphMinX -= xp; graphMaxX += xp; graphMinY -= yp; graphMaxY += yp;
  }
  drawnGraphRevision = graphSnapshot.revision;
  drawnGraphGeneration = graphSnapshot.generation;
  drawnGraphAutoScale = graphAutoScale;
  drawnGraphBounds[0] = graphMinX; drawnGraphBounds[1] = graphMaxX;
  drawnGraphBounds[2] = graphMinY; drawnGraphBounds[3] = graphMaxY;
  constexpr std::uint32_t background = 0x07100D, panel = 0x10231B, plot = 0x0B1813;
  constexpr std::uint32_t grid = 0x1B342A, edge = 0x365347;
  constexpr std::uint32_t text = 0xE2F2E9, muted = 0x8AA89A;
  constexpr std::uint32_t accent = 0x00B281, trace = 0x2AE3A4;
  if (full) {
    pros::screen::set_eraser(background);
    pros::screen::erase();
    pros::screen::set_eraser(accent);
    pros::screen::erase_rect(0, 0, BRAIN_SCREEN_WIDTH - 1, 1);

    // BACK button
    pros::screen::set_eraser(panel);
    pros::screen::erase_rect(10, 10, 90, 40);
    pros::screen::set_pen(accent);
    pros::screen::draw_line(25, 20, 20, 25);
    pros::screen::draw_line(20, 25, 25, 30);
    pros::screen::set_pen(text);
    pros::screen::print(pros::E_TEXT_MEDIUM, 34, 18, "BACK");
    pros::screen::set_eraser(background);
    pros::screen::set_pen(accent);
    pros::screen::print(pros::E_TEXT_MEDIUM, 110, 18, "AON");
    pros::screen::set_pen(text);
    pros::screen::print(pros::E_TEXT_MEDIUM, 160, 18, "LIVE GRAPH");
    pros::screen::set_pen(muted);
    pros::screen::print(pros::E_TEXT_SMALL, 390, 9, "SAMPLES");
    pros::screen::set_pen(edge);
    pros::screen::draw_line(149, 18, 149, 33);
    pros::screen::draw_line(10, 43, BRAIN_SCREEN_WIDTH - 10, 43);

  } else {
    pros::screen::set_eraser(background);
    pros::screen::erase_rect(0, 44, BRAIN_SCREEN_WIDTH - 1, 204);
    pros::screen::erase_rect(382, 21, 475, 40);
  }
  pros::screen::set_pen(text);
  pros::screen::print(pros::E_TEXT_SMALL, 390, 23, "%d/%d", count, GRAPH_BUFFER_SIZE);
  // Graph bounds
  const int graphX1 = 40, graphY1 = 50;
  const int graphX2 = BRAIN_SCREEN_WIDTH - 40, graphY2 = BRAIN_SCREEN_HEIGHT - 60;
  const int graphW = graphX2 - graphX1;
  const int graphH = graphY2 - graphY1;

  pros::screen::set_eraser(plot);
  pros::screen::erase_rect(graphX1, graphY1, graphX2, graphY2);
  pros::screen::set_pen(grid);
  for (int i = 1; i < 5; ++i) {
    const int x = graphX1 + i * graphW / 5;
    pros::screen::draw_line(x, graphY1, x, graphY2);
  }
  for (int i = 1; i < 4; ++i) {
    const int y = graphY1 + i * graphH / 4;
    pros::screen::draw_line(graphX1, y, graphX2, y);
  }
  pros::screen::set_pen(edge);
  pros::screen::draw_line(graphX1, graphY1, graphX1, graphY2); // Y axis
  pros::screen::draw_line(graphX1, graphY2, graphX2, graphY2); // X axis

  // Draw data points
  const double xRange = graphMaxX - graphMinX;
  const double yRange = graphMaxY - graphMinY;
  if (count > 0 && std::isfinite(xRange) && std::isfinite(yRange) &&
      xRange > 0 && yRange > 0) {
    pros::screen::set_pen(trace);
    const int oldest = (writeIndex + GRAPH_BUFFER_SIZE - count) % GRAPH_BUFFER_SIZE;
    int screenPrevX = 0, screenPrevY = 0;
    bool havePrevious = false;
    std::uint32_t previousSegment = 0;
    for (int i = 0; i < count; ++i) {
      const auto& point = points[(oldest + i) % GRAPH_BUFFER_SIZE];
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        havePrevious = false;
        continue;
      }
      const double x = std::clamp((point.x - graphMinX) / xRange, 0.0, 1.0);
      const double y = std::clamp((point.y - graphMinY) / yRange, 0.0, 1.0);
      const int screenCurrX = graphX1 + static_cast<int>(x * graphW);
      const int screenCurrY = graphY2 - static_cast<int>(y * graphH);
      if (havePrevious && previousSegment == point.segment) {
        pros::screen::draw_line(screenPrevX, screenPrevY, screenCurrX, screenCurrY);
      } else {
        pros::screen::fill_circle(screenCurrX, screenCurrY, 2);
      }
      screenPrevX = screenCurrX;
      screenPrevY = screenCurrY;
      havePrevious = true;
      previousSegment = point.segment;
    }
  }
  if (count == 0) {
    pros::screen::set_pen(muted);
    pros::screen::print(pros::E_TEXT_SMALL, 198, 108, "No samples yet");
  }

  // Display axis labels
  pros::screen::set_eraser(background);
  pros::screen::set_pen(muted);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 40, graphY1 - 5, "%5.1f", graphMaxY);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 40, graphY2 - 5, "%5.1f", graphMinY);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 5, graphY2 + 1, "%.1f", graphMinX);
  pros::screen::print(pros::E_TEXT_SMALL, graphX2 - 20, graphY2 + 1, "%.1f", graphMaxX);

  drawSampleStatus(graphSnapshot.state, graphSchedule.period, 125, 194);

  // Display current values
  pros::screen::set_eraser(panel);
  pros::screen::erase_rect(40, 205, 230, 236);
  pros::screen::erase_rect(250, 205, 440, 236);
  pros::screen::set_eraser(accent);
  pros::screen::erase_rect(40, 205, 42, 236);
  pros::screen::erase_rect(250, 205, 252, 236);
  pros::screen::set_eraser(panel);
  pros::screen::set_pen(text);
  if (count > 0) {
    const auto& latest = points[(writeIndex + GRAPH_BUFFER_SIZE - 1) % GRAPH_BUFFER_SIZE];
    pros::screen::print(pros::E_TEXT_MEDIUM, 54, 212,
      std::abs(latest.x) < 1e6 ? "X: %.2f" : "X: %.4g", latest.x);
    pros::screen::print(pros::E_TEXT_MEDIUM, 264, 212,
      std::abs(latest.y) < 1e6 ? "Y: %.2f" : "Y: %.4g", latest.y);
  } else {
    pros::screen::print(pros::E_TEXT_MEDIUM, 54, 212, "X: --");
    pros::screen::print(pros::E_TEXT_MEDIUM, 264, 212, "Y: --");
  }
}

void GuiDebug::HandleLiveGraphTouch() {
  pros::screen_touch_status_s_t touch = readTouch();
  if (touch.touch_status > 0) {
    int x = touch.x;
    int y = touch.y;

    // BACK button
    if (x >= 10 && x <= 90 && y >= 10 && y <= 40) {
      DisplayDebugMenu();
      currentScreen = DebugMenu;

      return;
    }
  }
}

}  // namespace aon
