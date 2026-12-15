#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include "../../../../../include/aon/tools/gui/ui/gui-layout.hpp"

namespace aon {

static int variablesPage = 0;
static constexpr int VARS_PER_PAGE = 2;
static const ui::Button variablesBack{50, 10, 130, 40, "BACK", pros::Color::dark_gray, pros::Color::white};
static const ui::Button variablesMenu{360, 10, 440, 40, "MENU", pros::Color::dark_gray, pros::Color::white};
static const ui::Button variablesPrev{20, 205, 100, 235, "PREV", pros::Color::dark_gray, pros::Color::white};
static const ui::Button variablesNext{380, 205, 460, 235, "NEXT", pros::Color::dark_gray, pros::Color::white};
static constexpr double variableSteps[]{-1.0, -0.1, -0.01, 0.01, 0.1, 1.0};

static ui::Button variableStepButton(int row, int step) {
  static const char* labels[]{"-1", "-0.1", "-0.01", "+0.01", "+0.1", "+1"};
  const int x = 22 + 74 * step;
  const int y = 70 + 70 * row;
  return {x, y, x + 66, y + 30, labels[step],
          step < 3 ? pros::Color::dark_red : pros::Color::dark_green, pros::Color::white};
}

static void drawVisibleVariableValues(const std::vector<GuiDebug::VariableEntry>& entries) {
  const int start = variablesPage * VARS_PER_PAGE;
  const int end = std::min(start + VARS_PER_PAGE, static_cast<int>(entries.size()));
  for (int i = start; i < end; ++i) {
    const int y = 50 + 70 * (i - start);
    char value[32];
    ui::formatDiagnosticValue(value, sizeof(value), entries[i].get());
    pros::screen::set_eraser(pros::Color::black);
    pros::screen::erase_rect(326, y, 468, y + 20);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 340, y, "%s", value);
  }
}

void GuiDebug::DisplayVariablesMenu() {
  beginDiagnosticDraw(VARS);
  if (variableEntries.empty() && variableRegister) variableRegister();
  const int totalPages = std::max(1, (static_cast<int>(variableEntries.size()) + VARS_PER_PAGE - 1) / VARS_PER_PAGE);
  variablesPage = std::clamp(variablesPage, 0, totalPages - 1);
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();
  variablesBack.draw();
  variablesMenu.draw();
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "VARIABLES");
  pros::screen::set_pen(pros::Color::light_gray);
  pros::screen::print(pros::E_TEXT_SMALL, 210, 220, "Page %d/%d", variablesPage + 1, totalPages);
  if (variableEntries.empty()) {
    pros::screen::print(pros::E_TEXT_MEDIUM, 96, 100, "No Variables Registered");
    return;
  }
  if (variablesPage > 0) variablesPrev.draw();
  if (variablesPage < totalPages - 1) variablesNext.draw();
  const int start = variablesPage * VARS_PER_PAGE;
  const int end = std::min(start + VARS_PER_PAGE, static_cast<int>(variableEntries.size()));
  for (int i = start; i < end; ++i) {
    const int row = i - start;
    const int y = 50 + 70 * row;
    char name[25];
    std::snprintf(name, sizeof(name), "%s", variableEntries[i].name.c_str());
    if (variableEntries[i].name.size() > 24) std::memcpy(name + 21, "...", 3);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 20, y, "%s", name);
    for (int step = 0; step < 6; ++step)
      variableStepButton(row, step).draw();
  }
  drawVisibleVariableValues(variableEntries);
}

void GuiDebug::HandleVariablesMenuTouch() {
  const auto touch = readTouch();
  if (touch.touch_status <= 0) return;
  if (variablesMenu.isHit(touch.x, touch.y)) {
    displayMainMenu();
    currentScreen = MainMenu;
    variablesPage = 0;
    return;
  }
  if (variablesBack.isHit(touch.x, touch.y)) {
    currentScreen = previousScreen;
    variablesPage = 0;
    if (previousScreen == DebugMenu) DisplayDebugMenu();
    else if (previousScreen == AutonRunner) DisplayAutonRunner();
    else if (previousScreen == DATA) DisplayDataMenu();
    return;
  }
  const int totalPages = (static_cast<int>(variableEntries.size()) + VARS_PER_PAGE - 1) / VARS_PER_PAGE;
  if (variablesPage > 0 && variablesPrev.isHit(touch.x, touch.y)) {
    --variablesPage;
    DisplayVariablesMenu();
    return;
  }
  if (variablesPage < totalPages - 1 && variablesNext.isHit(touch.x, touch.y)) {
    ++variablesPage;
    DisplayVariablesMenu();
    return;
  }
  const int start = variablesPage * VARS_PER_PAGE;
  const int end = std::min(start + VARS_PER_PAGE, static_cast<int>(variableEntries.size()));
  for (int i = start; i < end; ++i) {
    for (int step = 0; step < 6; ++step) {
      const auto button = variableStepButton(i - start, step);
      if (button.isHit(touch.x, touch.y)) {
        armVariableRepeat(button.x1, button.y1, button.x2, button.y2);
        variableEntries[i].apply(variableSteps[step]);
        drawVisibleVariableValues(variableEntries);
        return;
      }
    }
  }
}

}  // namespace aon
