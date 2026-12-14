#include "../../../../include/aon/tools/gui/gui-debug.hpp"

#include "aon/tools/gui/ui/gui-layout.hpp"
#include <algorithm>

namespace aon {

bool GuiDebug::configureDiagnosticRates(std::uint32_t graphMs, std::uint32_t mapMs,
                                       std::uint32_t renderMs) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  if (samplerTask || graphMs < 50 || graphMs > 1000 || mapMs < 50 || mapMs > 1000 ||
      renderMs < 100 || renderMs > 1000) return false;
  graphSchedule.period = graphMs;
  mapSchedule.period = mapMs;
  renderPeriodMs = renderMs;
  return true;
}

void GuiDebug::selectDiagnosticScreen(GuiScreen screen) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  diagnosticScreen = screen;
  const bool inDebug = screen >= DebugMenu && screen <= FieldMapper;
  auto activate = [](Schedule& schedule, bool active) {
    if (schedule.active == active) return;
    schedule.active = active;
    ++schedule.generation;
    ++schedule.segment;
    schedule.next = pros::millis();
  };
  activate(graphSchedule, screen == LiveGraph);
  activate(mapSchedule, inDebug || mapCapture);
  activate(dataSchedule, screen == DATA);
}

void GuiDebug::setMapCapture(bool enabled) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  mapCapture = enabled;
  const bool active = enabled || (diagnosticScreen >= DebugMenu && diagnosticScreen <= FieldMapper);
  if (active != mapSchedule.active) {
    mapSchedule.active = active;
    ++mapSchedule.generation;
    ++mapSchedule.segment;
    mapSchedule.next = pros::millis();
  }
}

void GuiDebug::setGraphDataProviders(std::function<double()> getX, std::function<double()> getY) {
  std::shared_ptr<const GraphProviders> replacement =
      std::make_shared<GraphProviders>(GraphProviders{getX, getY});
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  graphProviders.swap(replacement);
  graphGetX.swap(getX);
  graphGetY.swap(getY);
  graphBufferCount = graphBufferIndex = 0;
  ++graphRevision;
  ++graphSchedule.generation;
  ++graphSchedule.segment;
  graphSchedule.state = {};
  graphSchedule.next = pros::millis();
}

void GuiDebug::setMapDataProvider(std::function<Pose()> getPose) {
  std::shared_ptr<const std::function<Pose()>> replacement =
      std::make_shared<std::function<Pose()>>(getPose);
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  mapProvider.swap(replacement);
  mapGetPose.swap(getPose);
  resetMapData();
}

void GuiDebug::setPoseReadyProvider(std::function<bool()> ready) {
  std::shared_ptr<const std::function<bool()>> replacement =
      std::make_shared<std::function<bool()>>(ready);
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  readyProvider.swap(replacement);
  poseReady.swap(ready);
  readinessChecked = false;
  ++mapSchedule.generation;
  ++mapSchedule.segment;
  mapSchedule.next = pros::millis();
}

bool GuiDebug::isPoseReady() {
  std::shared_ptr<const std::function<bool()>> ready;
  { std::lock_guard<pros::Mutex> lock(diagnosticMutex); ready = readyProvider; }
  return !ready || !*ready || (*ready)();
}

bool GuiDebug::cachedPoseReady() {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  if (!readyProvider || !*readyProvider) return true;
  return readinessChecked && readinessValue && pros::millis() - readinessTimeMs <
      std::max<std::uint32_t>(500, 3 * mapSchedule.period);
}

void GuiDebug::invokeResetHandler() {
  const auto it = resetHandlers.find(activeResetHandlerName);
  if (it == resetHandlers.end()) return;
  const auto handler = it->second;
  {
    std::lock_guard<pros::Mutex> lock(diagnosticMutex);
    if (diagnosticResetting) return;
    diagnosticResetting = true;
    readinessChecked = false;
    for (auto* schedule : {&graphSchedule, &mapSchedule, &dataSchedule}) {
      ++schedule->generation;
      ++schedule->segment;
      schedule->state.status = SampleStatus::Waiting;
    }
  }
  handler();  // Bounded GUI action; never execute user code under the data lock.
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  diagnosticResetting = false;
  renderedScreen = MainMenu;
  for (auto* schedule : {&graphSchedule, &mapSchedule, &dataSchedule}) schedule->next = pros::millis();
}

void GuiDebug::appendGraph(double x, double y, std::uint32_t timeMs) {
  auto& state = graphSchedule.state;
  if (!std::isfinite(x) || !std::isfinite(y)) {
    state.status = SampleStatus::Invalid;
    ++state.invalid;
    ++graphSchedule.segment;
    return;
  }
  if (state.hasSample) state.maxIntervalMs = std::max(state.maxIntervalMs, timeMs - state.timeMs);
  state.hasSample = true;
  state.timeMs = timeMs;
  state.status = SampleStatus::Ready;
  graphBuffer[graphBufferIndex] = {x, y, timeMs, graphSchedule.segment};
  graphBufferIndex = (graphBufferIndex + 1) % GRAPH_BUFFER_SIZE;
  graphBufferCount = std::min(graphBufferCount + 1, GRAPH_BUFFER_SIZE);
  ++graphRevision;
}

void GuiDebug::AddGraphPoint(double x, double y) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  appendGraph(x, y, pros::millis());
}

void GuiDebug::appendMap(double x, double y, double theta, std::uint32_t timeMs) {
  auto& state = mapSchedule.state;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(theta)) {
    state.status = SampleStatus::Invalid;
    ++state.invalid;
    ++mapSchedule.segment;
    return;
  }
  if (mapBufferCount > 0) {
    const int previous = (mapBufferIndex + MAP_BUFFER_SIZE - 1) % MAP_BUFFER_SIZE;
    if (mapMeta[previous].segment == mapSchedule.segment) {
      const auto& prev = mapBuffer[previous];
      mapTotalDist += std::hypot(x - prev.x, y - prev.y);
    }
  }
  if (state.hasSample) state.maxIntervalMs = std::max(state.maxIntervalMs, timeMs - state.timeMs);
  state.hasSample = true;
  state.timeMs = timeMs;
  state.status = SampleStatus::Ready;
  mapBuffer[mapBufferIndex] = {x, y, theta};
  mapMeta[mapBufferIndex] = {timeMs, mapSchedule.segment};
  mapBufferIndex = (mapBufferIndex + 1) % MAP_BUFFER_SIZE;
  mapBufferCount = std::min(mapBufferCount + 1, MAP_BUFFER_SIZE);
  ++mapSerial;
  ++mapRevision;
}

void GuiDebug::AddMapPoint(double x, double y, double theta) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  appendMap(x, y, theta, pros::millis());
}

void GuiDebug::ClearMapPath() {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  resetMapData();
}

void GuiDebug::resetMapData() {
  mapBufferCount = mapBufferIndex = 0;
  mapTotalDist = 0;
  mapSerial = 0;
  ++mapReset;
  ++mapRevision;
  ++mapSchedule.generation;
  ++mapSchedule.segment;
  mapSchedule.state = {};
  mapSchedule.next = pros::millis();
}

void GuiDebug::sampleDiagnostics() {
  // A single task services independent deadlines; expired slots are never replayed.
  for (int kind = 0; kind < 3; ++kind) {
    std::shared_ptr<const GraphProviders> graph;
    std::shared_ptr<const std::function<Pose()>> pose;
    std::shared_ptr<const std::function<bool()>> ready;
    std::uint32_t generation, deadline, period;
    int first = 0, count = 0;
    auto& schedule = kind == 0 ? graphSchedule : kind == 1 ? mapSchedule : dataSchedule;
    {
      std::lock_guard<pros::Mutex> lock(diagnosticMutex);
      if (diagnosticResetting || !schedule.active ||
          static_cast<std::int32_t>(pros::millis() - schedule.next) < 0) continue;
      generation = schedule.generation;
      deadline = schedule.next;
      period = schedule.period;
      // Keep only this sample's providers alive while calling them outside the lock.
      if (kind == 0) graph = graphProviders;
      else if (kind == 1) { pose = mapProvider; ready = readyProvider; }
      else {
        first = dataFirst;
        count = std::min(6, std::max(0, static_cast<int>(dataEntries.size()) - first));
      }
    }
    const auto started = pros::millis();
    bool available = false;
    double x = 0, y = 0;
    Pose p;
    bool sourceReady = true;
    DataSnapshot values;
    if (kind == 0 && graph && graph->x && graph->y) {
      x = graph->x(); y = graph->y(); available = true;
    } else if (kind == 1) {
      sourceReady = !ready || !*ready || (*ready)();
      if (sourceReady && pose && *pose) { p = (*pose)(); available = true; }
    } else if (kind == 2) {
      values.first = first; values.count = count;
      for (int i = 0; i < count; ++i) {
        const auto& getter = dataEntries[first + i].getter;
        values.values[i] = getter ? getter() : NAN;
        values.valid[i] = std::isfinite(values.values[i]);
      }
      available = count > 0;
    }
    const auto completed = pros::millis();
    std::lock_guard<pros::Mutex> lock(diagnosticMutex);
    // A clear, source change or pause makes an in-flight result obsolete.
    if (generation != schedule.generation || !schedule.active) continue;
    if (kind == 1) {
      readinessChecked = true;
      readinessValue = sourceReady;
      readinessTimeMs = completed;
    }
    auto& state = schedule.state;
    state.durationMs = completed - started;
    if (state.durationMs > 5) ++state.overruns;
    const auto missed = (completed - deadline) / period;
    state.missed += missed;
    schedule.next = deadline + (missed + 1) * period;
    if (missed) ++schedule.segment;
    if (!available) {
      state.status = SampleStatus::Unavailable;
      ++schedule.segment;
    } else if (kind == 0) appendGraph(x, y, completed);
    else if (kind == 1) appendMap(p.x, p.y, p.theta, completed);
    else {
      state.status = SampleStatus::Ready;
      if (state.hasSample) state.maxIntervalMs = std::max(state.maxIntervalMs, completed - state.timeMs);
      state.hasSample = true; state.timeMs = completed;
      for (int i = 0; i < count; ++i) if (!values.valid[i]) {
        state.status = SampleStatus::Invalid; ++state.invalid;
      }
      values.state = state;
      dataValues = values;
    }
  }
}

void GuiDebug::samplingLoop() {
  while (true) { sampleDiagnostics(); pros::delay(10); }
}

bool GuiDebug::startDiagnosticSampling() {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  if (samplerTask) return true;
  samplerTask = std::make_unique<pros::Task>([this] { samplingLoop(); },
      TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "GUI samples");
  if (!static_cast<pros::task_t>(*samplerTask)) {
    samplerTask.reset();
    graphSchedule.state.status = mapSchedule.state.status = dataSchedule.state.status = SampleStatus::Unavailable;
    return false;
  }
  registrationsFrozen = true;
  return true;
}

void GuiDebug::captureGraphSnapshot() {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  // Refresh status every time; unchanged history does not need another copy.
  if (graphSnapshot.revision != graphRevision)
    std::copy_n(graphBuffer, graphBufferCount, graphSnapshot.points);
  graphSnapshot.count = graphBufferCount;
  graphSnapshot.index = graphBufferIndex;
  graphSnapshot.state = graphSchedule.state;
  graphSnapshot.revision = graphRevision;
  graphSnapshot.generation = graphSchedule.generation;
}

void GuiDebug::captureMapSnapshot() {
  {
    std::lock_guard<pros::Mutex> lock(diagnosticMutex);
    mapSnapshot.count = mapBufferCount;
    mapSnapshot.firstSerial = mapSerial - mapBufferCount;
    mapSnapshot.totalDist = mapTotalDist;
    mapSnapshot.state = mapSchedule.state;
    mapSnapshot.reset = mapReset;
    if (mapSnapshot.revision != mapRevision) {
      for (int i = 0; i < mapBufferCount; ++i) {
        const int index = (mapBufferIndex + MAP_BUFFER_SIZE - mapBufferCount + i) % MAP_BUFFER_SIZE;
        mapSnapshot.points[i] = mapBuffer[index];
        mapSnapshot.meta[i] = mapMeta[index];
      }
      mapSnapshot.revision = mapRevision;
    }
    if (seenMapReset != mapReset) {
      seenMapReset = mapReset;
      mapStartSerial = mapEndSerial = -1;
      arcMeasured = false; arcResult = {}; mapMode = MapMode::SELECT;
      mapMarkExpired = false;
    }
  }
  const auto first = static_cast<std::int64_t>(mapSnapshot.firstSerial);
  if (mapStartSerial >= 0 && mapStartSerial < first) {
    mapStartSerial = mapEndSerial = -1;
    arcMeasured = false; arcResult = {};
    mapMarkExpired = true;
  }
  arcStartIndex = mapStartSerial < 0 ? -1 : static_cast<int>(mapStartSerial - first);
  dispEndIndex = mapEndSerial < 0 ? -1 : static_cast<int>(mapEndSerial - first);
}

bool GuiDebug::mapMeasurementContinuous(int start, int end) const {
  return start >= 0 && end > start && end < mapSnapshot.count &&
      mapSnapshot.meta[start].segment == mapSnapshot.meta[end].segment;
}

void GuiDebug::captureDataSnapshot(int first) {
  std::lock_guard<pros::Mutex> lock(diagnosticMutex);
  if (first != dataFirst) {
    dataFirst = first;
    ++dataSchedule.generation;
    dataSchedule.next = pros::millis();
    dataValues = {}; dataValues.first = first;
    dataSchedule.state = {};
  }
  dataSnapshot = dataValues;
  dataSnapshot.state = dataSchedule.state;
}

bool GuiDebug::acceptTouch(const pros::screen_touch_status_s_t& touch) {
  touchEvent = touch;
  repeating = false;
  if (touch.touch_status == pros::E_TOUCH_RELEASED) {
    touchObserved = true;
    lastPressCount = touch.press_count;
    lastReleaseCount = touch.release_count;
    touchDown = repeatArmed = false;
    return false;
  }
  if (touch.touch_status != pros::E_TOUCH_PRESSED && touch.touch_status != pros::E_TOUCH_HELD) {
    touchDown = true; repeatArmed = false;
    return false;
  }
  // V5 increments press_count during HELD auto-repeat without a physical release.
  const bool newPress = touchObserved && touch.press_count != lastPressCount &&
      touch.release_count != lastReleaseCount;
  touchObserved = true;
  lastPressCount = touch.press_count;
  lastReleaseCount = touch.release_count;
  if (!touchDown || newPress) {
    touchDown = true; repeatArmed = false;
    return true;
  }
  if (!repeatArmed || currentScreen != VARS) return false;
  if (touch.x < repeatX1 || touch.x > repeatX2 || touch.y < repeatY1 || touch.y > repeatY2) {
    repeatArmed = false;
    return false;
  }
  if (static_cast<std::int32_t>(pros::millis() - repeatAt) < 0) return false;
  repeating = true;
  repeatAt = pros::millis() + 150;
  return true;
}

void GuiDebug::armVariableRepeat(int x1, int y1, int x2, int y2) {
  if (repeating) return;
  repeatArmed = true;
  repeatX1 = x1; repeatY1 = y1; repeatX2 = x2; repeatY2 = y2;
  repeatAt = pros::millis() + 500;
}

bool GuiDebug::beginDiagnosticDraw(GuiScreen screen) {
  selectDiagnosticScreen(screen);
  const bool full = renderedScreen != screen;
  renderedScreen = screen;
  return full;
}

const char* GuiDebug::sampleStatusLabel(const SampleState& state, std::uint32_t period,
                                      std::uint32_t age) {
  return state.status == SampleStatus::Waiting ? "WAITING" :
      state.status == SampleStatus::Invalid ? "INVALID" :
      state.status == SampleStatus::Unavailable ? "UNAVAILABLE" : !state.hasSample ? "WAITING" :
      age >= std::max<std::uint32_t>(500, 3 * period) ? "STALE" : "LIVE";
}

void GuiDebug::drawSampleStatus(const SampleState& state, std::uint32_t period, int x, int y) {
  const auto age = pros::millis() - state.timeMs;
  const char* label = sampleStatusLabel(state, period, age);
  pros::screen::set_pen(pros::Color::yellow);
  if (state.hasSample) pros::screen::print(pros::E_TEXT_SMALL, x, y, "%s %lums M%lu O%lu", label,
      static_cast<unsigned long>(age), static_cast<unsigned long>(state.missed),
      static_cast<unsigned long>(state.overruns));
  else pros::screen::print(pros::E_TEXT_SMALL, x, y, "%s", label);
}

// ============================================================================
// Debug Registration Methods
// ============================================================================

void GuiDebug::AddTestFunctionInternal(const std::string& name, std::function<int()> fn) {
  // Prevent duplicates by name
  for (const auto& [existingName, _] : testFunctions) {
    if (existingName == name) {
      return;
    }
  }
  testFunctions.emplace_back(name, std::move(fn));
}

void GuiDebug::registerTestFunction(int (*func)(), const std::string& name) {
  AddTestFunctionInternal(name, func);
}

void GuiDebug::registerTestFunction(const std::function<int()>& func, const std::string& name) {
  AddTestFunctionInternal(name, func);
}

void GuiDebug::registerTestFunction(void (*func)(), const std::string& name) {
  AddTestFunctionInternal(name, [func]() -> int {
    if (func) func();
    return 0;
  });
}

void GuiDebug::setVariableRegister(const std::function<void()>& Register) {
  variableRegister = Register;
}

void GuiDebug::setTestRegister(const std::function<void()>& Register) {
  testRegister = Register;
}

void GuiDebug::registerDataEntry(const std::string& name, std::function<double()> getter) {
  if (registrationsFrozen) return;
  for (const auto& e : dataEntries) {
    if (e.name == name) return;
  }
  dataEntries.push_back({name, std::move(getter)});
}

void GuiDebug::setDataRegister(const std::function<void()>& Register) {
  dataRegister = Register;
}

int GuiDebug::invokeSelectedAuton() {
  if (!isPoseReady()) return -1;
  if (selectedAutonInvoker) return selectedAutonInvoker();
  if (selectedAuton.routine) return selectedAuton.routine();
  return 0;
}

// ============================================================================
// Field Mapper Methods
// ============================================================================

// ============================================================================
// Debug Display Methods (Delegated to Subsystems)
// ============================================================================

void GuiDebug::DisplayDebugMenu() {
  renderedScreen = MainMenu;
  selectDiagnosticScreen(DebugMenu);
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Title
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "DEBUG MENU");

  // BACK button
  pros::screen::set_eraser(pros::Color::dark_gray);
  pros::screen::erase_rect(10, 10, 90, 40);
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_MEDIUM, 20, 18, "BACK");

  pros::screen::set_eraser(mapCapture ? pros::Color::dark_green : pros::Color::dark_gray);
  pros::screen::erase_rect(345, 10, 475, 40);
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_SMALL, 350, 18, mapCapture ? "KEEP REC: ON" : "KEEP REC: OFF");

  // Buttons for debug options
  const int cols = 3, rows = 2, gap = 10;
  const int startX = 20, startY = 65;
  const int btnWidth = (BRAIN_SCREEN_WIDTH - 2 * startX - (cols - 1) * gap) / cols;
  const int btnHeight = (BRAIN_SCREEN_HEIGHT - startY - startX - (rows - 1) * gap) / rows;
  
  struct BtnInfo {
    const char* text1;
    const char* text2;
    int col, row;
  };
  
  BtnInfo buttons[] = {
    {"Registered", "Autons", 0, 0},
    {"Live", "Graph", 1, 0},
    {"Variables", "", 2, 0},
    {"Auton", "Runner", 0, 1},
    {"Data", "", 1, 1},
    {"Field", "Map", 2, 1},
  };
  
  for (int i = 0; i < 6; ++i) {
    int x = startX + buttons[i].col * (btnWidth + gap);
    int y = startY + buttons[i].row * (btnHeight + gap);
    
    pros::screen::set_eraser(pros::Color::light_gray);
    pros::screen::erase_rect(x, y, x + btnWidth, y + btnHeight);
    pros::screen::set_pen(pros::Color::black);
    pros::screen::print(pros::E_TEXT_SMALL, x + 5, y + 8, buttons[i].text1);
    if (buttons[i].text2[0] != '\0') {
      pros::screen::print(pros::E_TEXT_SMALL, x + 5, y + 28, buttons[i].text2);
    }
  }
}

// ============================================================================
// Main Menu Touch Handler Override
// ============================================================================

void GuiDebug::handleMainMenuTouch(const pros::screen_touch_status_s_t& touchStatus) {
  if (DebugBtn.isHit(touchStatus.x, touchStatus.y)) {
    DisplayDebugMenu();
    currentScreen = DebugMenu;
  } else {
    Gui::handleMainMenuTouch(touchStatus);
  }
}

// ============================================================================
// Debug Touch Handlers (Delegated to Subsystems)
// ============================================================================

void GuiDebug::HandleDebugMenuTouch() {
  const auto touch = readTouch();
  if (touch.touch_status > 0) {
    int x = touch.x;
    int y = touch.y;

    if (x >= 345 && x <= 475 && y >= 10 && y <= 40) {
      setMapCapture(!mapCapture);
      DisplayDebugMenu();
      return;
    }
    // BACK button
    if (x >= 10 && x <= 90 && y >= 10 && y <= 40) {
      displayMainMenu();
      currentScreen = MainMenu;
      return;
    }

    const int cols = 3, rows = 2, gap = 10;
    const int startX = 20, startY = 65;
    const int btnWidth = (BRAIN_SCREEN_WIDTH - 2 * startX - (cols - 1) * gap) / cols;
    const int btnHeight = (BRAIN_SCREEN_HEIGHT - startY - startX - (rows - 1) * gap) / rows;

    for (int i = 0; i < cols * rows; ++i) {
      int btnX = startX + (i % cols) * (btnWidth + gap);
      int btnY = startY + (i / cols) * (btnHeight + gap);
      
      if (x >= btnX && x <= btnX + btnWidth && y >= btnY && y <= btnY + btnHeight) {
        switch (i) {
          case 0: DisplayRegisteredAutonsMenu(); currentScreen = RegisteredFunctions; break;
          case 1: DisplayLiveGraph(); currentScreen = LiveGraph; break;
          case 2: previousScreen = DebugMenu; DisplayVariablesMenu(); currentScreen = VARS; break;
          case 3: DisplayAutonRunner(); currentScreen = AutonRunner; break;
          case 4: DisplayDataMenu(); currentScreen = DATA; break;
          case 5: DisplayFieldMapper(); currentScreen = FieldMapper; break;
        }
        return;
      }
    }
  }
}

// ============================================================================
// Overridden GUI Loop
// ============================================================================

void GuiDebug::mainLoop() {
  auto lastScreen = currentScreen;
  std::uint32_t renderAt = pros::millis();
  while (true) {
    selectDiagnosticScreen(currentScreen);
    if (acceptTouch(pros::screen::touch_status())) {
      const auto& TouchStatus = touchEvent;
      switch (currentScreen) {
        case MainMenu:
          handleMainMenuTouch(TouchStatus);
          break;
        case AutonMenu:
          handleAutonMenuTouch();
          break;
        case RedAutons:
          handleRedAutonMenuTouch();
          break;
        case BlueAutons:
          handleBlueAutonMenuTouch();
          break;
        case SkillAutons:
          handleSkillsMenuTouch();
          break;
        case DebugMenu:
          HandleDebugMenuTouch();
          break;
        case RegisteredFunctions:
          HandleRegisteredAutonsMenuTouch();
          break;
        case AutonRunner:
          HandleAutonRunnerTouch();
          break;
        case VARS:
          HandleVariablesMenuTouch();
          break;
        case DATA:
          HandleDataMenuTouch();
          break;
        case LiveGraph:
          HandleLiveGraphTouch();
          break;
        case FieldMapper:
          HandleFieldMapperTouch();
          break;
        case PiLink:
          handlePiLinkTouch(TouchStatus);
          break;
        default:
          break;
      }
    }
    if (currentScreen != lastScreen) {
      repeatArmed = false;
      lastScreen = currentScreen;
      selectDiagnosticScreen(currentScreen);
      if (currentScreen != LiveGraph && currentScreen != FieldMapper && currentScreen != DATA)
        renderedScreen = MainMenu;
      renderAt = pros::millis();
    }
    if (currentScreen == PiLink) updatePiLink();
    const auto now = pros::millis();
    if (static_cast<std::int32_t>(now - renderAt) >= 0) {
      if (currentScreen == LiveGraph) DisplayLiveGraph();
      else if (currentScreen == FieldMapper) DisplayFieldMapper();
      else if (currentScreen == DATA) DisplayDataMenu();
      else if (currentScreen == AutonRunner) DisplayAutonRunner();
      renderAt = pros::millis() + renderPeriodMs;
    }
    pros::delay(20);
  }
}

// ============================================================================
// Initialize
// ============================================================================

void GuiDebug::initialize() {
  if (initialized.exchange(true)) return;
  if (testRegister) testRegister();
  if (variableRegister) variableRegister();
  if (dataRegister) dataRegister();
  // Preserve setup-time direct callback assignment; runtime changes use setters.
  if (!graphProviders && (graphGetX || graphGetY)) setGraphDataProviders(graphGetX, graphGetY);
  if (!mapProvider && mapGetPose) setMapDataProvider(mapGetPose);
  if (!readyProvider && poseReady) setPoseReadyProvider(poseReady);
  startDiagnosticSampling();
  // Share CPU with the sampler so a CPU-bound faulty provider cannot starve touch/rendering.
  pros::Task::current().set_priority(TASK_PRIORITY_DEFAULT - 1);
  Gui::initialize();
}

}  // namespace aon
