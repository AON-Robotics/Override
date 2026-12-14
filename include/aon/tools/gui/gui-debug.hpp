
#ifndef AON_TOOLS_GUI_DEBUG_HPP_
#define AON_TOOLS_GUI_DEBUG_HPP_
#include "gui.hpp"
#include "aon/math/pose.hpp"
#include "pros/colors.h"
#include <map>
#include <string>
#include <type_traits>
#include <atomic>
#include <memory>
#include <mutex>
#include "pros/rtos.hpp"


namespace aon {

// Debug-specific GUI class - extends Gui with debug functionality
class GuiDebug : public Gui {
public:
  // Container to store test/auton functions and their names
  std::vector<std::pair<std::string, std::function<int()>>> testFunctions;
  
  // Optional lazy register that user code can set to seed tests on demand
  std::function<void()> testRegister = nullptr;

  // Variable changer registry: type-erased so any T supporting + and - can be stored
  struct VariableEntry {
    std::string name;
    std::function<double()> get;         // read current value as double
    std::function<void(double)> apply;   // add a delta to the variable
  };
  std::vector<VariableEntry> variableEntries;
  std::function<void()> variableRegister = nullptr;

  // Data viewer registry: name + getter for live data display
  struct DataEntry {
    std::string name;
    std::function<double()> getter;
  };
  std::vector<DataEntry> dataEntries;
  std::function<void()> dataRegister = nullptr;

  // Live graph data buffer
  struct GraphPoint {
    double x;
    double y;
    std::uint32_t timeMs = 0, segment = 0;
  };
  static constexpr int GRAPH_BUFFER_SIZE = 300;
  GraphPoint graphBuffer[GRAPH_BUFFER_SIZE] = {};
  int graphBufferIndex = 0;
  int graphBufferCount = 0;  // number of valid samples (0..GRAPH_BUFFER_SIZE)
  double graphMinX = -10.0, graphMaxX = 10.0;
  double graphMinY = -10.0, graphMaxY = 10.0;
  bool graphAutoScale = true;

  // User provides data by setting these callbacks
  std::function<double()> graphGetX = nullptr;
  std::function<double()> graphGetY = nullptr;

  // Named reset handler registry; user registers handlers and picks active one
  std::map<std::string, std::function<void()>> resetHandlers;
  std::string activeResetHandlerName;

  // Register a named reset handler (overwrites existing with same name)
  void registerResetHandler(const std::string& name, const std::function<void()>& handler) { resetHandlers[name] = handler; activeResetHandlerName = name; }

  // Invoke the active reset handler (no-op if not set or not found)
  void invokeResetHandler() override;

  // ── Field Mapper ──────────────────────────────────────────────────────────

  static constexpr int MAP_BUFFER_SIZE = 600;
  Pose mapBuffer[MAP_BUFFER_SIZE] = {};
  int      mapBufferCount  = 0;   // number of valid points (0..MAP_BUFFER_SIZE)
  double   mapTotalDist    = 0.0; // cumulative distance traveled (inches)

  // Arc measurement state
  enum class MapMode { SELECT, DISPLACEMENT, ARC };
  MapMode mapMode = MapMode::SELECT;

  int  arcStartIndex = -1;  // index into mapBuffer where arc/disp start was set; -1 = not set
  int  dispEndIndex  = -1;  // index into mapBuffer where disp end was set; -1 = not set
  bool arcMeasured   = false;
  struct ArcResult {
    double radius;       // inches — robot center (pass directly to driveInArc)
    double innerRadius;  // inches — inner drive wheel
    double outerRadius;  // inches — outer drive wheel
    double arcLength;    // inches
    double chordLength;  // inches
    double deltaHeading; // degrees
    bool   valid = false;
  } arcResult = {};

  // User provides live pose via this callback
  std::function<Pose()> mapGetPose = nullptr;
  std::function<bool()> poseReady = nullptr;

  // Register the pose provider (called once in globals/opcontrol setup)
  void setMapDataProvider(std::function<Pose()> getPose) override;
  void setPoseReadyProvider(std::function<bool()> ready) override;

  // Setup only. Providers must read synchronized cached sources without I/O or sleeps.
  bool configureDiagnosticRates(std::uint32_t graphMs, std::uint32_t mapMs,
                                std::uint32_t renderMs);
  // Keep map acquisition active outside DEBUG until explicitly disabled.
  void setMapCapture(bool enabled);

  // Append a new pose sample; computes running distance
  void AddMapPoint(double x, double y, double theta);  // theta in degrees (matches Pose)

  // Erase all recorded path data and reset arc state
  void ClearMapPath();

  // Constructor
  GuiDebug() = default; // Default to use TESTING_AUTONOMOUS for conditional display
  ~GuiDebug() override = default;

  // Override initialize to include debug setup
  virtual void initialize() override;

  // Debug menu display methods (delegated to subsystems)
  void DisplayDebugMenu();
  void DisplayRegisteredAutonsMenu();
  void DisplayAutonRunner();
  void DisplayLiveGraph();
  void DisplayVariablesMenu();
  void DisplayDataMenu();
  void DisplayFieldMapper();

  // Override main menu touch handler to handle DEBUG button
  virtual void handleMainMenuTouch(const pros::screen_touch_status_s_t& touchStatus) override;

  // Debug touch handler methods (delegated to subsystems)
  void HandleDebugMenuTouch();
  void HandleRegisteredAutonsMenuTouch();
  void HandleAutonRunnerTouch();
  void HandleLiveGraphTouch();
  void HandleVariablesMenuTouch();
  void HandleDataMenuTouch();
  void HandleFieldMapperTouch();

  // Override the type-erased virtual; called by the template in the base class
  void variableChangerImpl(const std::string& name,std::function<double()> get,std::function<void(double)> apply) override {
    for (const auto& e : variableEntries) {
      if (e.name == name) return;
    }
    variableEntries.push_back({name, std::move(get), std::move(apply)});
  }

  // Allow user code to provide a register
  void setVariableRegister(const std::function<void()>& Register);

  // API: register a data entry for the Data screen
  void registerDataEntry(const std::string& name, std::function<double()> getter) override;
  void setDataRegister(const std::function<void()>& Register) override;

  // Allow user code to provide a register that calls registerTestFunction(...)
  void setTestRegister(const std::function<void()>& Register);

  // Register test functions
  void registerTestFunction(int (*func)(), const std::string& name);
  void registerTestFunction(const std::function<int()>& func, const std::string& name);
  void registerTestFunction(void (*func)(), const std::string& name);

  // Allow user code to set data providers for live graph
  void setGraphDataProviders(std::function<double()> getX, std::function<double()> getY);

  // Add a new data point to the graph buffer
  void AddGraphPoint(double x, double y);

protected:
  enum class SampleStatus { Waiting, Ready, Unavailable, Invalid };
  struct SampleState {
    SampleStatus status = SampleStatus::Waiting;
    std::uint32_t timeMs = 0, durationMs = 0, maxIntervalMs = 0;
    std::uint32_t missed = 0, overruns = 0, invalid = 0;
    bool hasSample = false;
  };
  struct Schedule {
    std::uint32_t period = 100, next = 0, generation = 0, segment = 0;
    bool active = false;
    SampleState state;
  } graphSchedule, mapSchedule{300}, dataSchedule{300};
  struct SampleMeta { std::uint32_t timeMs = 0, segment = 0; };
  struct GraphSnapshot {
    GraphPoint points[GRAPH_BUFFER_SIZE]{};
    int count = 0, index = 0;
    SampleState state;
    std::uint64_t revision = 0;
    std::uint32_t generation = 0;
  } graphSnapshot;
  struct MapSnapshot {
    Pose points[MAP_BUFFER_SIZE]{};
    SampleMeta meta[MAP_BUFFER_SIZE]{};
    int count = 0;
    double totalDist = 0;
    std::uint64_t firstSerial = 0;
    SampleState state;
    std::uint64_t revision = 0;
    std::uint32_t reset = 0;
  } mapSnapshot;
  struct DataSnapshot {
    double values[6]{};
    bool valid[6]{};
    int first = 0, count = 0;
    SampleState state;
  } dataValues, dataSnapshot;
  std::uint64_t graphRevision = 0, mapRevision = 0;
  std::uint64_t drawnGraphRevision = ~std::uint64_t{0}, drawnMapRevision = ~std::uint64_t{0};
  std::uint32_t drawnGraphGeneration = 0, drawnMapReset = 0;
  double drawnGraphBounds[4]{};
  bool drawnGraphAutoScale = false, drawnArcMeasured = false, drawnMarkExpired = false;
  MapMode drawnMapMode = MapMode::SELECT;
  std::int64_t drawnMapStart = -2, drawnMapEnd = -2;
  int drawnDataPage = -1;
  char drawnDataValues[6][32]{};
  struct GraphProviders { std::function<double()> x, y; };
  std::shared_ptr<const GraphProviders> graphProviders;
  std::shared_ptr<const std::function<Pose()>> mapProvider;
  std::shared_ptr<const std::function<bool()>> readyProvider;
  pros::Mutex diagnosticMutex;
  std::unique_ptr<pros::Task> samplerTask;
  std::atomic<bool> initialized{false};
  SampleMeta mapMeta[MAP_BUFFER_SIZE]{};
  int mapBufferIndex = 0, dataFirst = 0;
  std::uint64_t mapSerial = 0;
  std::int64_t mapStartSerial = -1, mapEndSerial = -1;
  std::uint32_t mapReset = 0, seenMapReset = 0, renderPeriodMs = 200;
  std::uint32_t lastRenderUs = 0, maxRenderUs = 0;
  bool mapCapture = false, registrationsFrozen = false, mapMarkExpired = false;
  bool diagnosticResetting = false, readinessChecked = false, readinessValue = false;
  std::uint32_t readinessTimeMs = 0;
  GuiScreen diagnosticScreen = MainMenu, renderedScreen = MainMenu;
  pros::screen_touch_status_s_t touchEvent{};
  bool touchDown = true, repeatArmed = false, repeating = false;
  bool touchObserved = false;
  std::int32_t lastPressCount = 0, lastReleaseCount = 0;
  int repeatX1 = 0, repeatY1 = 0, repeatX2 = 0, repeatY2 = 0;
  std::uint32_t repeatAt = 0;

  void selectDiagnosticScreen(GuiScreen screen);
  void sampleDiagnostics();
  void samplingLoop();
  bool startDiagnosticSampling();
  void appendGraph(double x, double y, std::uint32_t timeMs);
  void appendMap(double x, double y, double theta, std::uint32_t timeMs);
  void resetMapData();  // caller holds diagnosticMutex
  void captureGraphSnapshot();
  void captureMapSnapshot();
  void captureDataSnapshot(int first);
  bool mapMeasurementContinuous(int start, int end) const;
  bool isPoseReady();
  bool cachedPoseReady();
  bool acceptTouch(const pros::screen_touch_status_s_t& touch);
  void armVariableRepeat(int x1, int y1, int x2, int y2);
  pros::screen_touch_status_s_t readTouch() override { return touchEvent; }
  bool beginDiagnosticDraw(GuiScreen screen);
  static const char* sampleStatusLabel(const SampleState& state, std::uint32_t period,
                                     std::uint32_t age);
  void drawSampleStatus(const SampleState& state, std::uint32_t period, int x, int y);

  // Override GUI loop to include debug screens
  virtual void mainLoop() override;

  // Internal helper to add unique entries by name
  void AddTestFunctionInternal(const std::string& name, std::function<int()> fn);

  // Helper to invoke selected auton
  int invokeSelectedAuton();
};

}  // namespace aon

#endif  // AON_TOOLS_GUI_DEBUG_HPP_
