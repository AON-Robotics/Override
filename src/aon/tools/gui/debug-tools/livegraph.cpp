#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include <algorithm>
#include <cmath>

namespace aon {

void GuiDebug::DisplayLiveGraph() {
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Title
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "LIVE GRAPH");

  // BACK button
  pros::screen::set_eraser(pros::Color::dark_gray);
  pros::screen::erase_rect(10, 10, 90, 40);
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_MEDIUM, 20, 18, "BACK");

  // Graph bounds
  const int graphX1 = 40, graphY1 = 50;
  const int graphX2 = BRAIN_SCREEN_WIDTH - 40, graphY2 = BRAIN_SCREEN_HEIGHT - 60;
  const int graphW = graphX2 - graphX1;
  const int graphH = graphY2 - graphY1;

  // Draw axis
  pros::screen::set_pen(pros::Color::light_gray);
  pros::screen::draw_line(graphX1, graphY1, graphX1, graphY2); // Y axis
  pros::screen::draw_line(graphX1, graphY2, graphX2, graphY2); // X axis

  // Draw grid
  pros::screen::set_pen(pros::Color::dark_gray);
  for (int i = 0; i <= 5; i++) {
    int x = graphX1 + (i * graphW / 5);
    int y = graphY2 + 3;
    if (i > 0 && i < 5) {
      pros::screen::draw_line(x, graphY2, x, graphY2 + 5);
    }
  }

  // Draw data points
  const double xRange = graphMaxX - graphMinX;
  const double yRange = graphMaxY - graphMinY;
  if (graphBufferCount > 0 && std::isfinite(xRange) && std::isfinite(yRange) &&
      xRange > 0 && yRange > 0) {
    pros::screen::set_pen(pros::Color::green);
    const int oldest = (graphBufferIndex + GRAPH_BUFFER_SIZE - graphBufferCount) % GRAPH_BUFFER_SIZE;
    int screenPrevX = 0, screenPrevY = 0;
    bool havePrevious = false;
    for (int i = 0; i < graphBufferCount; ++i) {
      const auto& point = graphBuffer[(oldest + i) % GRAPH_BUFFER_SIZE];
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        havePrevious = false;
        continue;
      }
      const double x = std::clamp((point.x - graphMinX) / xRange, 0.0, 1.0);
      const double y = std::clamp((point.y - graphMinY) / yRange, 0.0, 1.0);
      const int screenCurrX = graphX1 + static_cast<int>(x * graphW);
      const int screenCurrY = graphY2 - static_cast<int>(y * graphH);
      if (havePrevious) {
        pros::screen::draw_line(screenPrevX, screenPrevY, screenCurrX, screenCurrY);
      } else {
        pros::screen::fill_circle(screenCurrX, screenCurrY, 2);
      }
      screenPrevX = screenCurrX;
      screenPrevY = screenCurrY;
      havePrevious = true;
    }
  }

  // Display axis labels
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 35, graphY1 - 5, "%.1f", graphMaxY);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 35, graphY2 - 5, "%.1f", graphMinY);
  pros::screen::print(pros::E_TEXT_SMALL, graphX1 - 5, graphY2 + 8, "%.1f", graphMinX);
  pros::screen::print(pros::E_TEXT_SMALL, graphX2 - 20, graphY2 + 8, "%.1f", graphMaxX);

  // Display current values
  if (graphBufferCount > 0) {
    const auto& latest = graphBuffer[(graphBufferIndex + GRAPH_BUFFER_SIZE - 1) % GRAPH_BUFFER_SIZE];
    pros::screen::print(pros::E_TEXT_SMALL, 40, BRAIN_SCREEN_HEIGHT - 40, "X: %.2f", latest.x);
    pros::screen::print(pros::E_TEXT_SMALL, BRAIN_SCREEN_WIDTH / 2 + 20, BRAIN_SCREEN_HEIGHT - 40, "Y: %.2f", latest.y);
  } else {
    pros::screen::print(pros::E_TEXT_SMALL, 40, BRAIN_SCREEN_HEIGHT - 40, "X: --");
    pros::screen::print(pros::E_TEXT_SMALL, BRAIN_SCREEN_WIDTH / 2 + 20, BRAIN_SCREEN_HEIGHT - 40, "Y: --");
  }
}

void GuiDebug::HandleLiveGraphTouch() {
  pros::screen_touch_status_s_t touch = pros::screen::touch_status();
  if (touch.touch_status > 0) {
    int x = touch.x;
    int y = touch.y;

    // BACK button
    if (x >= 10 && x <= 90 && y >= 10 && y <= 40) {
      DisplayDebugMenu();
      currentScreen = DebugMenu;
      pros::delay(300);
      return;
    }
  }
}

}  // namespace aon
