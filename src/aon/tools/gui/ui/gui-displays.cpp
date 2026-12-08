#include "../../../../../include/aon/tools/gui/gui.hpp"
#include "../../../../../include/aon/constants.hpp"
#include "../../../../../include/aon/tools/gui/ui/gui-layout.hpp"

#include <algorithm>
#include <cinttypes>

#include "aon/coprocessor/coprocessor.hpp"

namespace aon {
namespace {

constexpr std::uint32_t kPiPingIntervalMs = 1000;
constexpr std::uint32_t kPiLinkRefreshMs = 100;
constexpr std::uint32_t kPiCommandCooldownMs = 750;
constexpr int kPiPoseControlsTop = 150;

const ui::Button kResetTracking{10, 195, 157, 231, "RESET TRACKING", pros::Color::blue};
const ui::Button kSetPose{166, 195, 313, 231, "SET POSE", pros::Color::blue};
const ui::Button kGetStatus{322, 195, 469, 231, "GET STATUS", pros::Color::blue};

struct PoseControl {
  ui::Button minus;
  ui::Button plus;
  const char* label;
  double coprocessor::OtosMeasurement::*value;
  double step;
  double limit;

  void drawValue(const coprocessor::OtosMeasurement& target) const {
    pros::screen::set_eraser(pros::Color::black);
    pros::screen::erase_rect(minus.x2 + 1, minus.y1, plus.x1 - 1, minus.y2);
    pros::screen::set_pen(pros::Color::white);
    pros::screen::print(pros::E_TEXT_SMALL, minus.x2 + 9, minus.y1 + 11, "%s %.0f",
                        label, target.*value);
  }
};

const PoseControl kPoseControls[] = {
    {{10, kPiPoseControlsTop, 42, 185, "-", pros::Color::dark_gray},
     {125, kPiPoseControlsTop, 157, 185, "+", pros::Color::dark_gray},
     "X", &coprocessor::OtosMeasurement::xInches, 1, 393},
    {{166, kPiPoseControlsTop, 198, 185, "-", pros::Color::dark_gray},
     {281, kPiPoseControlsTop, 313, 185, "+", pros::Color::dark_gray},
     "Y", &coprocessor::OtosMeasurement::yInches, 1, 393},
    {{322, kPiPoseControlsTop, 354, 185, "-", pros::Color::dark_gray},
     {437, kPiPoseControlsTop, 469, 185, "+", pros::Color::dark_gray},
     "H", &coprocessor::OtosMeasurement::headingDegrees, 5, 180},
};

void drawPiMutationButtons(bool enabled) {
  for (auto button : {kResetTracking, kSetPose}) {
    if (!enabled) button.bg = pros::Color::dark_gray;
    button.draw(pros::E_TEXT_SMALL);
  }
}

bool canTestPiMutation() {
  // The bench controls require a disabled robot or a standalone setup where
  // driver control cannot move it. The service also guards the debug runner.
  return pros::competition::is_disabled() ||
         (!pros::competition::is_connected() &&
          (TESTING_AUTONOMOUS || pros::Controller(pros::E_CONTROLLER_MASTER).is_connected() == 0));
}

const char* resultText(const coprocessor::CommandResult& result) {
  using coprocessor::CommandOutcome;
  if (result.error) return coprocessor::name(*result.error);
  switch (result.outcome) {
    case CommandOutcome::Unknown: return "RESULT UNAVAILABLE";
    case CommandOutcome::Pending: return result.roundTripMs ? "ACK OK / VERIFYING POSE" : "WAITING FOR ACK";
    case CommandOutcome::Acknowledged: return "ACK OK";
    case CommandOutcome::TimedOut: return "ACK TIMEOUT";
    case CommandOutcome::TimedOutBeforeDispatch: return "EXPIRED BEFORE SEND";
    case CommandOutcome::WriteFailed: return "USB WRITE FAILED";
    case CommandOutcome::Disconnected: return "DISCONNECTED";
    case CommandOutcome::Rejected: return "REJECTED";
    case CommandOutcome::HardwareFailure: return "HARDWARE_FAILURE";
    case CommandOutcome::Busy: return "BUSY";
    case CommandOutcome::InvalidArguments: return "INVALID_ARGUMENTS";
    case CommandOutcome::AutonomousActive: return "AUTONOMOUS ACTIVE";
    case CommandOutcome::PoseAdopted: return "POSE SYNCED";
    case CommandOutcome::CheckpointEnded: return "CHECKPOINT ENDED";
    case CommandOutcome::PoseMismatch: return "POSE MISMATCH";
  }
  return "RESULT UNAVAILABLE";
}

const char* poseUnavailable(coprocessor::OtosSyncState state) {
  using coprocessor::OtosSyncState;
  switch (state) {
    case OtosSyncState::Tracking: return "OTOS pose unavailable";
    case OtosSyncState::AwaitingAcknowledgment: return "OTOS paused: waiting for ACK";
    case OtosSyncState::AwaitingPose: return "ACK OK: waiting for fresh OTOS pose";
    case OtosSyncState::Uncertain: return "OTOS frame uncertain: inspect status and re-set pose";
  }
  return "OTOS pose unavailable";
}

}  // namespace

void Gui::displayMainMenu() {
  // Ensure the screen is cleared at the start of each display function
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  aon::DrawAONLogo((BRAIN_SCREEN_WIDTH - 225) / 2, (BRAIN_SCREEN_HEIGHT - 225) / 4);

  // Display the current selected autonomous routine at the top center
  pros::screen::set_pen(pros::Color::white); // Default color for "NO AUTON"
  if (selectedAutonName == "None") {
    pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "NO AUTON");
  } else {
    pros::screen::set_pen(pros::Color::green);
    pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, selectedAutonName.c_str());
  }

  AutonsBtn.draw(pros::E_TEXT_LARGE);
  PiLinkBtn.draw(pros::E_TEXT_LARGE);
  if (TESTING_AUTONOMOUS) DebugBtn.draw(pros::E_TEXT_LARGE);
}

void Gui::openPiLink() {
  if (!coprocessor::linkStatus().txAvailable) coprocessor::start();

  currentScreen = PiLink;
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();
  backBtnGray.draw();
  pros::screen::set_pen(pros::Color::white);
  constexpr char title[] = "PI LINK";
  constexpr int titleWidth = (sizeof(title) - 1) * 12;
  const int titleY = (backBtnGray.y1 + backBtnGray.y2 - 16) / 2;
  pros::screen::print(pros::E_TEXT_MEDIUM, (BRAIN_SCREEN_WIDTH - titleWidth) / 2, titleY, title);

  for (const auto& control : kPoseControls) {
    control.minus.draw(pros::E_TEXT_SMALL);
    control.plus.draw(pros::E_TEXT_SMALL);
    control.drawValue(piTargetPose);
  }
  piMutationControlsEnabled = canTestPiMutation();
  drawPiMutationButtons(piMutationControlsEnabled);
  kGetStatus.draw(pros::E_TEXT_SMALL);

  piLinkPressCount = pros::screen::touch_status().press_count;
  const auto nowMs = pros::millis();
  lastPiPingMs = nowMs - kPiPingIntervalMs;
  lastPiLinkRefreshMs = nowMs - kPiLinkRefreshMs;
  updatePiLink();
}

void Gui::handlePiLinkTouch(const pros::screen_touch_status_s_t& touchStatus) {
  if ((touchStatus.touch_status != pros::E_TOUCH_PRESSED &&
       touchStatus.touch_status != pros::E_TOUCH_HELD) ||
      touchStatus.press_count == piLinkPressCount) return;
  piLinkPressCount = touchStatus.press_count;
  const int x = touchStatus.x, y = touchStatus.y;
  if (backBtnGray.isHit(x, y)) {
    currentScreen = MainMenu;
    displayMainMenu();
    return;
  }
  for (const auto& control : kPoseControls) {
    const bool minus = control.minus.isHit(x, y);
    if (minus || control.plus.isHit(x, y)) {
      auto& value = piTargetPose.*control.value;
      value = std::clamp(value + (minus ? -control.step : control.step),
                         -control.limit, control.limit);
      control.drawValue(piTargetPose);
      return;
    }
  }

  using namespace coprocessor;
  if (piRequestResult.outcome == CommandOutcome::Pending) return;
  const auto nowMs = pros::millis();
  if (lastPiCommandMs && nowMs - *lastPiCommandMs < kPiCommandCooldownMs) return;

  CommandSubmission submission;
  if (kGetStatus.isHit(x, y)) {
    piRequestName = "GET_STATUS";
    submission = getStatus();
  } else {
    const bool reset = kResetTracking.isHit(x, y);
    if (!reset && !kSetPose.isHit(x, y)) return;
    if (!canTestPiMutation()) return;  // The screen explains how to enable the bench controls.
    piRequestName = reset ? "RESET_TRACKING" : "SET_POSE";
    submission = reset ? resetTracking() : setPose(piTargetPose);
  }
  if (submission.id) lastPiCommandMs = nowMs;
  piRequestId = submission.id;
  piRequestResult = {submission.outcome};
}

void Gui::updatePiLink() {
  const auto nowMs = pros::millis();
  if (nowMs - lastPiLinkRefreshMs < kPiLinkRefreshMs) return;
  lastPiLinkRefreshMs = nowMs;

  using namespace coprocessor;
  if (piRequestResult.outcome == CommandOutcome::Pending) {
    piRequestResult = commandResult(piRequestId);
    if (piRequestResult.otosStatus) {
      piOtosStatus = piRequestResult.otosStatus;
      piStatusMs = nowMs;
    }
  }
  const auto status = linkStatus();
  if (status.txAvailable && piRequestResult.outcome != CommandOutcome::Pending &&
      nowMs - lastPiPingMs >= kPiPingIntervalMs && ping() != 0) {
    lastPiPingMs = nowMs;
  }

  const bool canMutate = canTestPiMutation();
  if (canMutate != piMutationControlsEnabled) {
    piMutationControlsEnabled = canMutate;
    drawPiMutationButtons(canMutate);
  }
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase_rect(0, 48, BRAIN_SCREEN_WIDTH - 1, kPiPoseControlsTop - 1);
  pros::screen::set_pen(pros::Color::white);
  pros::screen::print(pros::E_TEXT_SMALL, 10, 48, "TX %s  PING ACK %s  ACKs %" PRIu32
                      "  Err %" PRIu32, status.txAvailable ? "ready" : "down",
                      status.recentPingAck ? "yes" : "no", status.acknowledgments, status.failures);
  if (status.lastRoundTripMs) {
    pros::screen::print(pros::E_TEXT_SMALL, 380, 48, "RTT %" PRIu32 " ms", *status.lastRoundTripMs);
  }
  if (piRequestName) {
    if (piRequestId) {
      pros::screen::print(pros::E_TEXT_SMALL, 10, 64, "%s #%" PRIu32 "  %s",
                          piRequestName, piRequestId, resultText(piRequestResult));
    } else {
      pros::screen::print(pros::E_TEXT_SMALL, 10, 64, "%s  %s",
                          piRequestName, resultText(piRequestResult));
    }
  }
  if (piOtosStatus) {
    const auto& otos = *piOtosStatus;
    pros::screen::print(pros::E_TEXT_SMALL, 10, 80, "OTOS %s  %s  SET POSE %s  (%" PRIu32 "s ago)",
                        name(otos.health), otos.ready() ? "READY" : "NOT READY",
                        otos.setPoseSupported ? "yes" : "no", (nowMs - piStatusMs) / 1000);
    pros::screen::print(pros::E_TEXT_SMALL, 10, 96, "Available %s  Init %s  %s  %s",
                        otos.available ? "yes" : "no", otos.initialized ? "yes" : "no",
                        name(otos.calibration), name(otos.streaming));
  } else {
    pros::screen::print(pros::E_TEXT_SMALL, 10, 80, "Press GET STATUS for OTOS health");
  }
  if (const auto& pose = status.otosPose) {
    pros::screen::print(pros::E_TEXT_SMALL, 10, 112, "OTOS X %.2f  Y %.2f in  H %.2f deg  Odom %s",
                        pose->xInches, pose->yInches, pose->headingDegrees,
                        otosFresh && otosFresh() ? "fresh" : "stale");
  } else {
    pros::screen::print(pros::E_TEXT_SMALL, 10, 112, "%s", poseUnavailable(status.otosSync));
  }
  pros::screen::print(pros::E_TEXT_SMALL, 10, 130, "%s", canMutate ?
                      "Keep robot still. Set pose target (in, deg)" :
                      "Disable robot or unplug controller for bench test");
}

void Gui::displayAutonMenu() {
  // Main AUTONS hub: shows current selection and navigates to Red/Blue/Skills submenus
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();
  aon::drawAutonSelections();

  // Display the current selected autonomous routine at the top center
  pros::screen::set_pen(pros::Color::white);
  if (selectedAutonName == "None") {
    pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, "NO AUTON");
  } else {
    pros::screen::set_pen(pros::Color::green);
    pros::screen::print(pros::E_TEXT_LARGE_CENTER, 1, selectedAutonName.c_str());
  }

  // Draw navigation buttons using UI helpers
  backBtnGray.draw();
  blueBtn.draw(pros::E_TEXT_LARGE);
  redBtn.draw(pros::E_TEXT_LARGE);
  skillsBtn.draw(pros::E_TEXT_LARGE);
}

void Gui::displayRedAutonMenu() {
  // Red-side autons list with three option buttons
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Set background to red
  pros::screen::set_eraser(pros::Color::red);
  pros::screen::erase();

  // Draw BACK button
  backBtnRed.draw();

  // Display the current selected autonomous routine at the top center
  pros::screen::set_pen(pros::Color::white);
  if (selectedAutonName == "None") {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, "NO AUTON");
  } else {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, selectedAutonName.c_str());
  }

  // Display "RED" in the center
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 4, "RED");

  // Draw auton selection buttons with red theme colors
  ui::Button aut1 = aut1Btn; aut1.bg = pros::Color::light_pink; aut1.label = redAutonOptions[0].buttonLabel;
  ui::Button aut2 = Aut2Btn; aut2.bg = pros::Color::crimson; aut2.label = redAutonOptions[1].buttonLabel;
  ui::Button aut3 = Aut3Btn; aut3.bg = pros::Color::red; aut3.label = redAutonOptions[2].buttonLabel;
  aut1.draw(pros::E_TEXT_LARGE);
  aut2.draw(pros::E_TEXT_LARGE);
  aut3.draw(pros::E_TEXT_LARGE);
}

void Gui::displayBlueAutonMenu() {
  // Blue-side autons list
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Set background to blue
  pros::screen::set_eraser(pros::Color::blue);
  pros::screen::erase();

  // Draw BACK button
  BackBtnBlue.draw();

  // Display the current selected autonomous routine at the top center
  pros::screen::set_pen(pros::Color::white);
  if (selectedAutonName == "None") {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, "NO AUTON");
  } else {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, selectedAutonName.c_str());
  }

  // Display "BLUE" in the center
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 4, "BLUE");

  // Draw auton selection buttons with blue theme colors
  ui::Button aut1 = aut1Btn; aut1.bg = pros::Color::sky_blue; aut1.label = blueAutonOptions[0].buttonLabel;
  ui::Button aut2 = Aut2Btn; aut2.bg = pros::Color::steel_blue; aut2.label = blueAutonOptions[1].buttonLabel;
  ui::Button aut3 = Aut3Btn; aut3.bg = pros::Color::blue; aut3.label = blueAutonOptions[2].buttonLabel;
  aut1.draw(pros::E_TEXT_LARGE);
  aut2.draw(pros::E_TEXT_LARGE);
  aut3.draw(pros::E_TEXT_LARGE);
}

void Gui::displaySkillsMenu() {
  // Skills autons list
  pros::screen::set_eraser(pros::Color::black);
  pros::screen::erase();

  // Set background to green
  pros::screen::set_eraser(pros::Color::green);
  pros::screen::erase();

  // Add a delay to allow the screen to load
  pros::delay(300);

  // Draw BACK button
  BackBtnGreen.draw();

  // Display the current selected autonomous routine at the top center
  pros::screen::set_pen(pros::Color::white);
  if (selectedAutonName == "None") {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, "NO AUTON");
  } else {
    pros::screen::print(pros::E_TEXT_MEDIUM_CENTER, 1, selectedAutonName.c_str());
  }

  // Display "SKILLS" in the center
  pros::screen::print(pros::E_TEXT_LARGE_CENTER, 4, "SKILLS");

  // Draw auton selection buttons with green theme colors
  ui::Button aut1 = aut1Btn; aut1.bg = pros::Color::light_green; aut1.label = skillsAutonOptions[0].buttonLabel;
  ui::Button aut2 = Aut2Btn; aut2.bg = pros::Color::yellow_green; aut2.label = skillsAutonOptions[1].buttonLabel;
  ui::Button aut3 = Aut3Btn; aut3.bg = pros::Color::green; aut3.label = skillsAutonOptions[2].buttonLabel;
  aut1.draw(pros::E_TEXT_LARGE);
  aut2.draw(pros::E_TEXT_LARGE);
  aut3.draw(pros::E_TEXT_LARGE);
}

}  // namespace aon
