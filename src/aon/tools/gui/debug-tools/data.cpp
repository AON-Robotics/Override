#include "../../../../../include/aon/tools/gui/gui-debug.hpp"
#include "../../../../../include/aon/tools/gui/ui/gui-layout.hpp"

namespace aon {

static int dataPage = 0;
static constexpr int DATA_PER_PAGE = 6;
static constexpr int DATA_ROW_HEIGHT = 22;
static const ui::Button dataBack{10, 7, 84, 37, "BACK", ui::diagnosticPanel, ui::diagnosticText};
static const ui::Button dataVars{300, 7, 370, 37, "VARS", ui::diagnosticPanel, ui::diagnosticAccent};
static const ui::Button dataReset{390, 7, 470, 37, "RESET", ui::diagnosticPanel, ui::diagnosticDanger};
static const ui::Button dataPrev{20, 205, 100, 235, "PREV", ui::diagnosticPanel, ui::diagnosticText};
static const ui::Button dataNext{380, 205, 460, 235, "NEXT", ui::diagnosticPanel, ui::diagnosticText};

void GuiDebug::DisplayDataMenu() {
  const bool entering = beginDiagnosticDraw(DATA);
  if (dataEntries.empty() && dataRegister && !registrationsFrozen) dataRegister();
  const int totalPages = std::max(1, (static_cast<int>(dataEntries.size()) + DATA_PER_PAGE - 1) / DATA_PER_PAGE);
  dataPage = std::clamp(dataPage, 0, totalPages - 1);
  const bool full = entering || drawnDataPage != dataPage;
  drawnDataPage = dataPage;
  const int startIdx = dataPage * DATA_PER_PAGE;
  const int endIdx = std::min(startIdx + DATA_PER_PAGE, static_cast<int>(dataEntries.size()));
  if (full) {
    pros::screen::set_eraser(ui::diagnosticBackground);
    pros::screen::erase();
    dataBack.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
    dataVars.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
    dataReset.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
    pros::screen::set_pen(ui::diagnosticText);
    pros::screen::print(pros::E_TEXT_MEDIUM, 104, 8, "DATA");
    pros::screen::set_pen(ui::diagnosticAccent);
    pros::screen::print(pros::E_TEXT_SMALL, 230, 10, "AON");
    pros::screen::set_pen(ui::diagnosticMuted);
    pros::screen::print(pros::E_TEXT_SMALL, 104, 26, "PAGE %d / %d", dataPage + 1, totalPages);
    pros::screen::print(pros::E_TEXT_SMALL, 12, 48, "%d ENTRIES", static_cast<int>(dataEntries.size()));
    if (dataPage > 0) dataPrev.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
    if (dataPage < totalPages - 1) dataNext.draw(pros::E_TEXT_MEDIUM, ui::diagnosticBorder);
    for (int i = startIdx; i < endIdx; ++i) {
      const int y = 70 + (i - startIdx) * DATA_ROW_HEIGHT;
      pros::screen::set_eraser(ui::diagnosticPanel);
      pros::screen::erase_rect(12, y, 468, y + 20);
      char name[37];
      std::snprintf(name, sizeof(name), "%s", dataEntries[i].name.c_str());
      if (dataEntries[i].name.size() > 36) std::memcpy(name + 33, "...", 3);
      pros::screen::set_pen(ui::diagnosticText);
      pros::screen::print(pros::E_TEXT_SMALL, 20, y + 4, "%s", name);
    }
  }
  if (dataEntries.empty()) {
    if (full) pros::screen::print(pros::E_TEXT_MEDIUM, 120, 100, "No Data Registered");
    return;
  }
  captureDataSnapshot(startIdx);
  const std::uint32_t age = pros::millis() - dataSnapshot.state.timeMs;
  const char* status = sampleStatusLabel(dataSnapshot.state, dataSchedule.period, age);
  pros::screen::set_eraser(ui::diagnosticBackground);
  pros::screen::erase_rect(205, 48, 479, 63);
  pros::screen::set_pen(std::strcmp(status, "LIVE") == 0 ? ui::diagnosticAccent :
      (std::strcmp(status, "INVALID") == 0 || std::strcmp(status, "UNAVAILABLE") == 0) ?
      ui::diagnosticDanger : ui::diagnosticWarning);
  char freshness[35];
  if (dataSnapshot.state.hasSample)
    std::snprintf(freshness, sizeof(freshness), "%s %lums M%lu O%lu", status,
        static_cast<unsigned long>(age), static_cast<unsigned long>(dataSnapshot.state.missed),
        static_cast<unsigned long>(dataSnapshot.state.overruns));
  else std::snprintf(freshness, sizeof(freshness), "%s", status);
  pros::screen::print(pros::E_TEXT_SMALL, 205, 48, "%s", freshness);
  for (int i = startIdx; i < endIdx; ++i) {
    const int row = i - startIdx;
    char value[32];
    if (row < dataSnapshot.count && dataSnapshot.valid[row])
      ui::formatDiagnosticValue(value, sizeof(value), dataSnapshot.values[row]);
    else std::snprintf(value, sizeof(value), "--");
    if (full || std::strcmp(drawnDataValues[row], value) != 0) {
      std::snprintf(drawnDataValues[row], sizeof(drawnDataValues[row]), "%s", value);
      const int y = 70 + row * DATA_ROW_HEIGHT;
      pros::screen::set_eraser(ui::diagnosticPanel);
      // Full redraw already cleared the row; updates still clear old, wider numbers.
      if (!full) pros::screen::erase_rect(326, y, 468, y + 20);
      pros::screen::set_pen(ui::diagnosticAccent);
      pros::screen::print(pros::E_TEXT_MEDIUM, 460 - static_cast<int>(std::strlen(value)) * 12, y + 2, "%s", value);
    }
  }
}

void GuiDebug::HandleDataMenuTouch() {
  const auto touch = readTouch();
  if (touch.touch_status <= 0) return;
  if (dataBack.isHit(touch.x, touch.y)) {
    DisplayDebugMenu();
    currentScreen = DebugMenu;
    dataPage = 0;
  } else if (dataVars.isHit(touch.x, touch.y)) {
    if (variableEntries.empty() && variableRegister) variableRegister();
    previousScreen = DATA;
    DisplayVariablesMenu();
    currentScreen = VARS;
  } else if (dataReset.isHit(touch.x, touch.y)) {
    invokeResetHandler();
    DisplayDataMenu();
  } else if (dataPage > 0 && dataPrev.isHit(touch.x, touch.y)) {
    --dataPage;
    DisplayDataMenu();
  } else if (dataPage < (static_cast<int>(dataEntries.size()) - 1) / DATA_PER_PAGE &&
             !dataEntries.empty() && dataNext.isHit(touch.x, touch.y)) {
    ++dataPage;
    DisplayDataMenu();
  }
}

}  // namespace aon
