#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include "../../../../../include/aon/tools/gui/ui/gui-layout.hpp"

namespace aon {

static int variablesPage = 0;
static constexpr int VARS_PER_PAGE = 2;
static const ui::Button variablesBack{10, 7, 84, 37, "BACK", ui::diagnosticPanel, ui::diagnosticText};
static const ui::Button variablesMenu{390, 7, 470, 37, "MENU", ui::diagnosticPanel, ui::diagnosticText};
static const ui::Button variablesPrev{20, 205, 100, 235, "PREV", ui::diagnosticPanel, ui::diagnosticText};
static const ui::Button variablesNext{380, 205, 460, 235, "NEXT", ui::diagnosticPanel, ui::diagnosticText};
static constexpr double variableSteps[]{-1.0, -0.1, -0.01, 0.01, 0.1, 1.0};

static ui::Button variableStepButton(int row, int step) {
  static const char* labels[]{"-1", "-0.1", "-0.01", "+0.01", "+0.1", "+1"};
  const int x = 22 + 74 * step;
  const int y = 76 + 74 * row;
  return {x, y, x + 66, y + 30, labels[step], ui::diagnosticPanel,
          step < 3 ? ui::diagnosticText : ui::diagnosticAccent};
}

static void drawVisibleVariableValues(const std::vector<GuiDebug::VariableEntry>& entries) {
  const int start = variablesPage * VARS_PER_PAGE;
  const int end = std::min(start + VARS_PER_PAGE, static_cast<int>(entries.size()));
  for (int i = start; i < end; ++i) {
    const int y = 48 + 74 * (i - start);
    char value[32];
    ui::formatDiagnosticValue(value, sizeof(value), entries[i].get());
    pros::screen::set_eraser(ui::diagnosticPanel);
    pros::screen::erase_rect(326, y, 468, y + 20);
    pros::screen::set_pen(ui::diagnosticAccent);
    pros::screen::print(pros::E_TEXT_MEDIUM, 460 - static_cast<int>(std::strlen(value)) * 12, y + 2, "%s", value);
  }
}

void GuiDebug::DisplayVariablesMenu() {
  beginDiagnosticDraw(VARS);
  if (variableEntries.empty() && variableRegister) variableRegister();
  const int totalPages = std::max(1, (static_cast<int>(variableEntries.size()) + VARS_PER_PAGE - 1) / VARS_PER_PAGE);
  variablesPage = std::clamp(variablesPage, 0, totalPages - 1);
  pros::screen::set_eraser(ui::diagnosticBackground);
  pros::screen::erase();
  variablesBack.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
  variablesMenu.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
  pros::screen::set_pen(ui::diagnosticText);
  pros::screen::print(pros::E_TEXT_MEDIUM, 104, 8, "VARIABLES");
  pros::screen::set_pen(ui::diagnosticAccent);
  pros::screen::print(pros::E_TEXT_SMALL, 230, 10, "AON");
  pros::screen::set_pen(ui::diagnosticMuted);
  pros::screen::print(pros::E_TEXT_SMALL, 104, 26, "PAGE %d / %d", variablesPage + 1, totalPages);
  if (variableEntries.empty()) {
    pros::screen::print(pros::E_TEXT_MEDIUM, 96, 100, "No Variables Registered");
    return;
  }
  if (variablesPage > 0) variablesPrev.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
  if (variablesPage < totalPages - 1) variablesNext.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
  const int start = variablesPage * VARS_PER_PAGE;
  const int end = std::min(start + VARS_PER_PAGE, static_cast<int>(variableEntries.size()));
  for (int i = start; i < end; ++i) {
    const int row = i - start;
    const int y = 46 + 74 * row;
    pros::screen::set_eraser(ui::diagnosticPanel);
    pros::screen::erase_rect(12, y, 468, y + 68);
    char name[37];
    std::snprintf(name, sizeof(name), "%s", variableEntries[i].name.c_str());
    if (variableEntries[i].name.size() > 36) std::memcpy(name + 33, "...", 3);
    pros::screen::set_pen(ui::diagnosticText);
    pros::screen::print(pros::E_TEXT_SMALL, 22, y + 4, "%s", name);
    for (int step = 0; step < 6; ++step)
      variableStepButton(row, step).draw(pros::E_TEXT_SMALL, ui::diagnosticBorder);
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
