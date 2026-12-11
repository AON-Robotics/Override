#pragma once
 
// Post-movement heading correction ("Pose Lock").
// Hardware-free core: everything that touches the robot goes through an `Io`
// object, so the logic can be unit-tested on a laptop.
 
#include <algorithm>   // pid.hpp uses std::clamp but does not include this itself
#include <cmath>
#include <cstdint>
#include "./pid/pid.hpp"
 
namespace aon {
 
/// Outcome of the translational movement that precedes a correction.
enum class MovementStatus {
  SUCCESS,         ///< Arrived within position tolerance
  TIMEOUT,         ///< Timer expired before arriving
  CANCELLED,       ///< Cancelled / autonomous disabled
  STALLED,         ///< Controller stopped (e.g. pure pursuit returned {0,0}) outside tolerance
  POSE_LOST,       ///< Odometry stopped publishing a fresh pose mid-movement
  INVALID_TARGET   ///< Target pose / path contained NaN or infinity; nothing was attempted
};
 
enum class HeadingResult {
  SUCCESS,         ///< Within tolerance for the full settling period, confirmed by fresh samples
  SKIPPED,         ///< Previous movement did not succeed; no correction attempted
  TIMEOUT,         ///< Did not settle in time
  CANCELLED,       ///< Cancelled / autonomous disabled
  INVALID_SENSOR,  ///< Heading unavailable, or stopped updating, at start or for too many samples
  INVALID_PARAMS   ///< Bad target heading or bad configuration
};
 
inline const char* toString(MovementStatus m) {
  switch (m) {
    case MovementStatus::SUCCESS: return "SUCCESS";
    case MovementStatus::TIMEOUT: return "TIMEOUT";
    case MovementStatus::CANCELLED: return "CANCELLED";
    case MovementStatus::STALLED: return "STALLED";
    case MovementStatus::POSE_LOST: return "POSE_LOST";
    case MovementStatus::INVALID_TARGET: return "INVALID_TARGET";
  }
  return "?";
}
 
inline const char* toString(HeadingResult r) {
  switch (r) {
    case HeadingResult::SUCCESS: return "SUCCESS";
    case HeadingResult::SKIPPED: return "SKIPPED";
    case HeadingResult::TIMEOUT: return "TIMEOUT";
    case HeadingResult::CANCELLED: return "CANCELLED";
    case HeadingResult::INVALID_SENSOR: return "INVALID_SENSOR";
    case HeadingResult::INVALID_PARAMS: return "INVALID_PARAMS";
  }
  return "?";
}
 
/// One consistent read of the heading sensor. The three fields MUST come from a single
/// read (one lock), so they describe the same sample.
struct HeadingSample {
  double degrees = NAN;          ///< Heading, clockwise degrees (may be unwrapped)
  bool valid = false;            ///< Sensor healthy (finite, IMU-backed) when the sample was produced
  std::uint32_t stampMs = 0;     ///< Time the sample was produced. Changes with every NEW sample.
};
 
/// There are deliberately NO default gains: the zero-initialised fields fail
/// validation, so every user must choose tuned values explicitly.
struct HeadingCorrectionConfig {
  double kP = 0;             ///< Output fraction per degree of error (output 1.0 == maxTurnRpm)
  double kI = 0;
  double kD = 0;
  double maxTurnRpm = 0;     ///< Output scale AND cap, in RPM
  double toleranceDeg = 0;   ///< |error| at or below this counts as "on target"
  std::uint32_t settleMs = 0;   ///< Must stay on target this long, confirmed by NEW samples
  std::uint32_t timeoutMs = 0;  ///< Hard limit for the whole correction
  std::uint32_t loopMs = 20;    ///< Loop period; also the PID's time step (kT). Odometry publishes heading every 20 ms, so a faster loop re-reads stale values and makes the D term jumpy
  std::uint32_t maxSampleAgeMs = 100;    ///< A sample older than this means the sensor stopped updating (>= 2-3 odometry periods)
  std::uint32_t invalidSampleLimit = 3;  ///< Consecutive unusable iterations tolerated
  double integralZoneDeg = INFINITY;     ///< PID start_integral
  double integralLimit = INFINITY;       ///< PID anti_windup
};
 
inline bool isValid(const HeadingCorrectionConfig& c) {
  return std::isfinite(c.kP) && c.kP > 0 && std::isfinite(c.kI) && c.kI >= 0 &&
         std::isfinite(c.kD) && c.kD >= 0 && std::isfinite(c.maxTurnRpm) &&
         c.maxTurnRpm > 0 && std::isfinite(c.toleranceDeg) && c.toleranceDeg > 0 &&
         c.toleranceDeg < 180 && c.timeoutMs > 0 && c.settleMs < c.timeoutMs && c.loopMs >= 1 && c.loopMs <= 100 &&
         c.maxSampleAgeMs >= c.loopMs &&
         c.invalidSampleLimit >= 1 && !std::isnan(c.integralZoneDeg) &&
         c.integralZoneDeg >= 0 && !std::isnan(c.integralLimit) && c.integralLimit >= 0;
}
 
/// Shortest signed angle from `current` to `target`, in (-180, 180].
/// Positive means clockwise (matches Drivetrain::turn). Works for any input range.
inline double shortestAngleError(double target, double current) {
  double e = std::fmod(target - current, 360.0);
  if (e > 180.0) e -= 360.0;
  else if (e <= -180.0) e += 360.0;
  return e;
}
 
/// Tracks "continuously within tolerance for settleMs". Time is whatever clock the caller feeds
/// it; the correction loop feeds SAMPLE timestamps, so only new samples can advance the window.
class SettleTracker {
  double tol;
  std::uint32_t settleMs;
  bool inTol = false;
  std::uint32_t since = 0;
 public:
  SettleTracker(double toleranceDeg, std::uint32_t settleMs)
      : tol(toleranceDeg), settleMs(settleMs) {}
  void reset() { inTol = false; }
  /// @return true once the error has stayed within tolerance for settleMs
  bool update(double errorDeg, std::uint32_t nowMs) {
    if (std::fabs(errorDeg) > tol) { inTol = false; return false; }
    if (!inTol) { inTol = true; since = nowMs; }
    return static_cast<std::uint32_t>(nowMs - since) >= settleMs;
  }
};
 
namespace detail {
template <class Io>
HeadingResult runCorrection(double target, const HeadingCorrectionConfig& cfg, Io& io) {
  PID pid(cfg.kP, cfg.kI, cfg.kD, cfg.loopMs / 1000.0, cfg.integralZoneDeg, cfg.integralLimit);
  SettleTracker settle(cfg.toleranceDeg, cfg.settleMs);
  const std::uint32_t start = io.nowMs();
  std::uint32_t bad = 0;
  std::uint32_t lastStamp = 0;
  bool haveStamp = false;
  bool primed = false;
 
  while (true) {
    if (io.cancelled()) return HeadingResult::CANCELLED;
 
    // Value, validity and timestamp come from ONE read, so they describe the same sample.
    const HeadingSample sample = io.headingSample();
    const std::uint32_t now = io.nowMs();   // after the read, so a slow read cannot make a late sample look early
    // The read can take time and the safety task may have stopped the drivetrain meanwhile. Re-check
    // BEFORE using the sample, so this iteration can neither report SUCCESS nor send a turn after a cancel.
    if (io.cancelled()) return HeadingResult::CANCELLED;   // POST-READ-CANCEL-CHECK
    const bool expired = static_cast<std::uint32_t>(now - start) >= cfg.timeoutMs;
 
    const bool usable = sample.valid && std::isfinite(sample.degrees) &&
                        static_cast<std::uint32_t>(now - sample.stampMs) <= cfg.maxSampleAgeMs;
    if (!usable) {
      // A bad value, or a sample so old that updates have stopped, says nothing about whether we
      // stayed in tolerance: the settle window must restart rather than span the gap.
      settle.reset();
      if (!primed || ++bad >= cfg.invalidSampleLimit) return HeadingResult::INVALID_SENSOR;
      if (expired) return HeadingResult::TIMEOUT;
      io.rotate(0.0);  // never drive on an unusable reading
      io.delayMs(cfg.loopMs);
      continue;
    }
    bad = 0;
 
    if (haveStamp && sample.stampMs == lastStamp) {
      // Same sample as last iteration: no new information. It cannot confirm settlement or change the command.
      if (expired) return HeadingResult::TIMEOUT;
      io.delayMs(cfg.loopMs);
      continue;
    }
    // A long gap between fresh samples means updates stopped for a while: restart the window.
    if (haveStamp && static_cast<std::uint32_t>(sample.stampMs - lastStamp) > cfg.maxSampleAgeMs) settle.reset();
    lastStamp = sample.stampMs;
    haveStamp = true;
 
    const double error = shortestAngleError(target, sample.degrees);
    const bool settled = settle.update(error, sample.stampMs);   // sample clock, not loop clock
    // The deadline wins: settling that completes at or after the timeout is not a success.
    if (expired) return HeadingResult::TIMEOUT;
    if (settled) return HeadingResult::SUCCESS;
 
    // PID::Output's first call computes derivative against last_error = 0 (a large
    // "kick"). Burn one call so the first real command has a sane derivative.
    if (!primed) { pid.Output(error, 0.0); primed = true; }
    const double out = pid.Output(error, 0.0);  // setpoint = wrapped error, pv = 0
 
    // Inside tolerance: command nothing (no needless correction), keep settling.
    const double rpm = std::fabs(error) <= cfg.toleranceDeg
                           ? 0.0
                           : std::clamp(out, -1.0, 1.0) * cfg.maxTurnRpm;
    io.rotate(rpm);
    io.delayMs(cfg.loopMs);
  }
}
}  // namespace detail
 
/// Io must provide:
///   uint32_t nowMs();  HeadingSample headingSample();  void rotate(double rpm);
///   void stop();  bool cancelled();  void delayMs(uint32_t ms);
/// Every exit path calls io.stop() exactly once.
/// `prior` is deliberately NOT defaulted: a caller must pass the real result of the movement it
/// just ran, so a forgotten argument can never be read as "the movement succeeded".
template <class Io>
HeadingResult correctHeading(double targetDeg, const HeadingCorrectionConfig& cfg, Io& io,
                             MovementStatus prior) {
  HeadingResult result;
  if (prior != MovementStatus::SUCCESS) result = HeadingResult::SKIPPED;
  else if (!std::isfinite(targetDeg) || !isValid(cfg)) result = HeadingResult::INVALID_PARAMS;
  else result = detail::runCorrection(targetDeg, cfg, io);
  io.stop();
  return result;
}
 
}  // namespace aon
 