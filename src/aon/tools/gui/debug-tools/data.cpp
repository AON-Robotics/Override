#include "../../../../../include/aon/tools/gui/gui-debug.hpp"

#include <cmath>

#include "aon/tools/gui/ui/gui-layout.hpp"

namespace aon {

// Pagination state for data menu
static int dataPage = 0;
static constexpr int DATA_PER_PAGE = 6;
static const ui::Button variablesButton{BRAIN_SCREEN_WIDTH - 180, 10, BRAIN_SCREEN_WIDTH - 110,
                                        38, "VARS", pros::Color::orange, pros::Color::black};
static const ui::Button resetButton{BRAIN_SCREEN_WIDTH - 90, 10, BRAIN_SCREEN_WIDTH - 10,
                                    38, "RESET", pros::Color::red};

void GuiDebug::DisplayDataMenu() {
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Title
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, TESTING_AUTONOMOUS ? "DATA" : "PI LINK");

  // BACK button (top left)
  const int backX1 = 10, backY1 = 10, backX2 = 80, backY2 = 38;
  pros::screen::set_eraser(pros::Color::dark_gray);
  pros::screen::erase_rect(backX1, backY1, backX2, backY2);
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_MEDIUM, backX1 + 8, backY1 + 6, "BACK");

  if (TESTING_AUTONOMOUS) {
    variablesButton.draw();
    resetButton.draw();
  }

  if (dataEntries.empty() && dataRegister) dataRegister();

  if (dataEntries.empty()) {
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 3, "No Data Registered");
    return;
  }

  if (TESTING_AUTONOMOUS) {
    pros::screen::set_pen(pros::Color::light_gray);
    pros::screen::print(pros::E_TEXT_SMALL, 10, 50, "Total Entries: %d", (int)dataEntries.size());
  }

  // Calculate pagination
  int totalPages = ((int)dataEntries.size() + DATA_PER_PAGE - 1) / DATA_PER_PAGE;
  if (dataPage >= totalPages) dataPage = totalPages - 1;
  if (dataPage < 0) dataPage = 0;

  int startIdx = dataPage * DATA_PER_PAGE;
  int endIdx = std::min(startIdx + DATA_PER_PAGE, (int)dataEntries.size());

  // Page indicator
  if (totalPages > 1) {
    pros::screen::set_pen(pros::Color::light_gray);
    char pageText[32];
    snprintf(pageText, sizeof(pageText), "Page %d/%d", dataPage + 1, totalPages);
    pros::screen::print(pros::E_TEXT_SMALL, BRAIN_SCREEN_WIDTH / 2 - 30, 28, pageText);
  }

  // Display data entries
  int y = 70; // Adjusted to avoid overlap with total entries text
  for (int i = startIdx; i < endIdx; ++i) {
    const auto& entry = dataEntries[i];
    double value = entry.getter ? entry.getter() : 0.0;

    // Build display strings via snprintf (matches VariableAdjuster pattern)
    char nameStr[64];
    char valueStr[32];
    snprintf(nameStr, sizeof(nameStr), "%s:", entry.name.c_str());
    if (std::isnan(value)) {
      snprintf(valueStr, sizeof(valueStr), "--");
    } else {
      snprintf(valueStr, sizeof(valueStr), "%.3f", value);
    }

    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 20, y, nameStr);
    pros::screen::set_pen(pros::Color::green);
    pros::screen::print(pros::E_TEXT_MEDIUM, BRAIN_SCREEN_WIDTH - 140, y, valueStr);

    y += 28;
  }

  // PREV button (bottom left)
  if (dataPage > 0) {
    const int prevX1 = 20, prevY1 = BRAIN_SCREEN_HEIGHT - 35;
    const int prevX2 = prevX1 + 80, prevY2 = prevY1 + 30;
    pros::screen::set_eraser(pros::Color::dark_gray);
    pros::screen::erase_rect(prevX1, prevY1, prevX2, prevY2);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, prevX1 + 12, prevY1 + 8, "PREV");
  }

  // NEXT button (bottom right)
  if (dataPage < totalPages - 1) {
    const int nextX1 = BRAIN_SCREEN_WIDTH - 100, nextY1 = BRAIN_SCREEN_HEIGHT - 35;
    const int nextX2 = nextX1 + 80, nextY2 = nextY1 + 30;
    pros::screen::set_eraser(pros::Color::dark_gray);
    pros::screen::erase_rect(nextX1, nextY1, nextX2, nextY2);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, nextX1 + 12, nextY1 + 8, "NEXT");
  }
}

void GuiDebug::HandleDataMenuTouch() {
  static uint32_t lastTouchMs = 0;
  const auto touch = pros::screen::touch_status();
  if (touch.touch_status <= 0) return;

  uint32_t now = pros::millis();
  if (now - lastTouchMs < 300) return;

  int x = touch.x;
  int y = touch.y;

  // BACK button
  {
    const int backX1 = 10, backY1 = 10, backX2 = 80, backY2 = 38;
    if (x >= backX1 && x <= backX2 && y >= backY1 && y <= backY2) {
      if (TESTING_AUTONOMOUS) {
        DisplayDebugMenu();
        currentScreen = DebugMenu;
      } else {
        displayMainMenu();
        currentScreen = MainMenu;
      }
      dataPage = 0;
      lastTouchMs = now + 300; // Add extra delay to prevent double-click
      pros::delay(300);
      return;
    }
  }

  if (TESTING_AUTONOMOUS && variablesButton.isHit(x, y)) {
    if (variableEntries.empty() && variableRegister) {
      variableRegister();
    }
    previousScreen = DATA;
    DisplayVariablesMenu();
    currentScreen = VARS;
    lastTouchMs = now;
    return;
  }

  if (TESTING_AUTONOMOUS && resetButton.isHit(x, y)) {
    invokeResetHandler();
    DisplayDataMenu();
    lastTouchMs = now;
    return;
  }
  // Pagination - PREV/NEXT
  {
    int totalPages = ((int)dataEntries.size() + DATA_PER_PAGE - 1) / DATA_PER_PAGE;

    // PREV button
    if (dataPage > 0) {
      const int prevX1 = 20, prevY1 = BRAIN_SCREEN_HEIGHT - 35;
      const int prevX2 = prevX1 + 80, prevY2 = prevY1 + 30;
      if (x >= prevX1 && x <= prevX2 && y >= prevY1 && y <= prevY2) {
        dataPage--;
        DisplayDataMenu();
        lastTouchMs = now;
        return;
      }
    }

    // NEXT button
    if (dataPage < totalPages - 1) {
      const int nextX1 = BRAIN_SCREEN_WIDTH - 100, nextY1 = BRAIN_SCREEN_HEIGHT - 35;
      const int nextX2 = nextX1 + 80, nextY2 = nextY1 + 30;
      if (x >= nextX1 && x <= nextX2 && y >= nextY1 && y <= nextY2) {
        dataPage++;
        DisplayDataMenu();
        lastTouchMs = now;
        return;
      }
    }
  }
}

}  // namespace aon
