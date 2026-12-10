#pragma once
#ifndef AON_TOOLS_GUI_HPP_
#define AON_TOOLS_GUI_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <functional>
#include "../../../api.h"
#include "aon/constants.hpp"
#include "aon/coprocessor/coprocessor.hpp"
#include "aon/math/pose.hpp"
#include "../function-reader.hpp"
#include "../gui-image-generator/gui-images.hpp"

extern volatile Alliance ALLIANCE;

namespace aon {
  class Gui;
  // Owning GUI instance. Access members via gui->method().
  extern std::unique_ptr<Gui> gui;
  
  namespace routines {
    int RedRoutine1();
    int RedRoutine2();
    int RedRoutine3();
    int BlueRoutine1();
    int BlueRoutine2();
    int BlueRoutine3();
    int SkillsRoutine1();
    int SkillsRoutine2();
    int SkillsRoutine3();
  }
    
  // Add other auton routine declarations as needed


// Forward declaration of FunctionReader for autonomous routines
extern std::unique_ptr<FunctionReader<int>> autonomousReader;

// GUI screen states
enum GuiScreen {
  MainMenu,
  AutonMenu,
  RedAutons,
  BlueAutons,
  SkillAutons,
  DebugMenu,
  RegisteredFunctions,
  AutonRunner,
  VARS,
  DATA,
  LiveGraph,
  FieldMapper,
  PiLink,
};

// Auton selection system

struct AutonOption {
  const char* name;
  int (*routine)();
  const char* buttonLabel = nullptr;
};

// Constants
static constexpr int autonOptionsCount = 3;

// Base Gui class - handles core GUI functionality without debug features
class Gui {
public:
  virtual ~Gui() = default;

  // Core auton selection: store the selected auton as an instance
  AutonOption selectedAuton = {"None", nullptr};
  std::string selectedAutonName = "None";
  // Optional invoker for debug-registered autons (used by GuiDebug)
  std::function<int()> selectedAutonInvoker = nullptr;
  // Runtime auton state (present here so callers referencing aon::gui compile)
  bool autonRunning = false;
  bool autonCompleted = false;
  
  // Preselected auton indices (1-3, 0 = none)
  int selectedRedAut = 0;
  int selectedBlueAut = 0;
  int selectedSkill = 0;

  // Screen management
  GuiScreen currentScreen = MainMenu;
  GuiScreen previousScreen = MainMenu;

  // 3rd option is for button label keep it to less than 4 characters
  // Auton routines for each alliance
  AutonOption redAutonOptions[autonOptionsCount] = {
    {"Black Beard", aon::routines::RedRoutine1, "BB"},
    {"Jack Sparrow", aon::routines::RedRoutine2, "JS"},
    {"Red AUT3", aon::routines::RedRoutine3, "RA3"},

  };
  
  AutonOption blueAutonOptions[autonOptionsCount] = {
    {"Black Beard", aon::routines::BlueRoutine1, "BB"},
    {"Jack Sparrow", aon::routines::BlueRoutine2, "JS"},
    {"Blue AUT3", aon::routines::BlueRoutine3, "BA3"},
  };
  
  AutonOption skillsAutonOptions[autonOptionsCount] = {
    {"Skills AUT1", aon::routines::SkillsRoutine1, "SA1"},
    {"Skills AUT2", aon::routines::SkillsRoutine2, "SA2"},
    {"Skills AUT3", aon::routines::SkillsRoutine3, "SA3"},
  };


  // Main initialization method (does not start the GUI loop task)
  virtual void initialize();
  void configurePiLink(bool txReady, std::function<bool()> otosFresh);

  // Screen display methods
  virtual void displayMainMenu();
  virtual void displayAutonMenu();
  virtual void displayRedAutonMenu();
  virtual void displayBlueAutonMenu();
  virtual void displaySkillsMenu();

  // Touch handler methods
  virtual void handleMainMenuTouch(const pros::screen_touch_status_s_t& touchStatus);
  virtual void handleAutonMenuTouch();
  virtual void handleRedAutonMenuTouch();
  virtual void handleBlueAutonMenuTouch();
  virtual void handleSkillsMenuTouch();
  virtual void setVariableRegister(const std::function<void()>&) {}
  virtual void variableChangerImpl(const std::string&,std::function<double()>,std::function<void(double)>) {}
  template <
    typename T,
    typename = std::void_t<
      decltype(std::declval<T>() + std::declval<T>()),
      decltype(std::declval<T>() - std::declval<T>())
    >
  >
  void variableChanger(T& variableRef, const std::string& name) {
    variableChangerImpl(name,
      [&variableRef]() -> double { return static_cast<double>(variableRef); },
      [&variableRef](double delta) { variableRef += static_cast<T>(delta); }
    );
  }
  virtual void setTestRegister(const std::function<void()>& /*Register*/ ) {}
  virtual void registerTestFunction(int (* /*func*/)(), const std::string& /*name*/) {}
  virtual void registerTestFunction(const std::function<int()>& /*func*/, const std::string& /*name*/) {}
  virtual void registerTestFunction(void (* /*func*/)(), const std::string& /*name*/) {}
  virtual void setGraphDataProviders(std::function<double()> /*getX*/, std::function<double()> /*getY*/) {}
  virtual void registerDataEntry(const std::string& /*name*/, std::function<double()> /*getter*/) {}
  virtual void setDataRegister(const std::function<void()>& /*Register*/) {}
  virtual void registerResetHandler(const std::string& /*name*/, const std::function<void()>& /*cb*/) {}
  virtual void invokeResetHandler() {}
  virtual void setMapDataProvider(std::function<Pose()> /*getPose*/) {}
  virtual void setPoseReadyProvider(std::function<bool()> /*ready*/) {}

  // Auton selection helper
  void selectAutonByList(Alliance alliance, int index1Based);
  // Invoke the currently selected auton. `GuiDebug` overrides this to
  // prefer debug-registered invokers; base `Gui` calls the normal
  // `selectedAutonRoutine` (or returns 0).
  virtual int invokeSelectedAuton();
  
protected:
  // Helper methods
  void applyPreselectedAuton();
  int displayInitializationMessage();
  void handlePiLinkTouch(const pros::screen_touch_status_s_t& touchStatus);
  void updatePiLink();
  
  // Virtual method for GUI loop - can be extended by derived classes
  virtual void mainLoop();

private:
  void openPiLink();

  std::function<bool()> otosFresh;
  bool piTxStartupFailed = false;
  std::uint32_t lastPiPingMs = 0;
  std::uint32_t lastPiLinkRefreshMs = 0;
  std::optional<std::uint32_t> lastPiCommandMs;
  std::int32_t piLinkPressCount = 0;
  bool piMutationControlsEnabled = false;
  const char* piRequestName = nullptr;
  coprocessor::RequestId piRequestId = 0;
  coprocessor::CommandResult piRequestResult;
  std::optional<coprocessor::OtosStatus> piOtosStatus;
  std::uint32_t piStatusMs = 0;
  coprocessor::OtosMeasurement piTargetPose{};
};

}

#endif  // AON_TOOLS_GUI_HPP_
