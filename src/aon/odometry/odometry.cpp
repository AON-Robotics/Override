#include "../include/aon/odometry/odometry.hpp"

#include <cstdlib>
#include <mutex>

#include "aon/coprocessor/coprocessor.hpp"

namespace aon {
namespace {
constexpr std::uint32_t kPoseTimeoutMs = 300;
constexpr double kSparkPositionWeight = 0.5;
constexpr double kMaximumSparkDisagreementInches = 6.0;
constexpr double kMaximumWheelStepInches = 6.0;
constexpr double kWheelInchesPerMotorRevolution =
    M_PI * DRIVE_WHEEL_DIAMETER * MOTOR_TO_DRIVE_RATIO;

bool rotationInches(pros::Rotation& sensor, bool reversed, double& inches) {
  const std::int32_t centidegrees = sensor.get_position();
  if (centidegrees == PROS_ERR) return false;
  inches = (reversed ? -1.0 : 1.0) * centidegrees / 100.0 *
           (M_PI * TRACKING_WHEEL_DIAMETER / 360.0);
  return true;
}

bool motorDegrees(pros::MotorGroup* group, double& degrees) {
  if (!group) return false;
  const auto positions = group->get_position_all();
  double total = 0.0;
  int count = 0;
  for (double position : positions) {
    if (std::isfinite(position)) { total += position; ++count; }
  }
  if (count == 0) return false;
  degrees = total / count;
  return true;
}

double motorUnitsPerRevolution(const pros::MotorGroup& group, std::uint8_t index) {
  switch (group.get_encoder_units(index)) {
    case pros::MotorUnits::degrees: return 360.0;
    case pros::MotorUnits::rotations: return 1.0;
    case pros::MotorUnits::counts:
      // V5 encoder ticks per output shaft revolution for each cartridge.
      switch (group.get_gearing(index)) {
        case pros::MotorGears::red: return 1800.0;
        case pros::MotorGears::green: return 900.0;
        case pros::MotorGears::blue: return 300.0;
        default: return 0.0;
      }
    default: return 0.0;
  }
}

bool holonomicWheelTravel(const pros::MotorGroup* group,
                          std::vector<double>& previousRotations,
                          bool hasBaseline, double& travel) {
  if (!group || previousRotations.empty()) return false;
  double total = 0.0;
  for (std::uint8_t i = 0; i < previousRotations.size(); ++i) {
    // PROS already applies the signed port's reversal to motor position.
    const double position = group->get_position(i);
    if (!std::isfinite(position)) return false;
    const double unitsPerRevolution = motorUnitsPerRevolution(*group, i);
    if (unitsPerRevolution == 0.0) return false;

    const double rotations = position / unitsPerRevolution;
    if (hasBaseline) {
      const double step = (rotations - previousRotations[i]) * kWheelInchesPerMotorRevolution;
      if (std::abs(step) > kMaximumWheelStepInches) return false;
      total += step;
    }
    previousRotations[i] = rotations;
  }
  travel = total / previousRotations.size();
  return true;
}

}  // namespace

Odometry::Odometry(short left, short right, short back, short gpsPort, short gyro)
    : headingFusion(V5_IMU_HEADING_SMOOTHING_SECONDS),
      encoderLeft(std::abs(left)), encoderRight(std::abs(right)),
      encoderBack(std::abs(back)),
      gps(gpsPort, GPS_INITIAL_X, GPS_INITIAL_Y, GPS_INITIAL_HEADING,
          GPS_X_OFFSET, GPS_Y_OFFSET),
      leftReversed(left < 0), rightReversed(right < 0), backReversed(back < 0)
#if GYRO_ENABLED
      , gyroscope(gyro)
#endif
{ resetInitial(); }

Odometry::Odometry(const Odometry& other)
    : headingFusion(V5_IMU_HEADING_SMOOTHING_SECONDS),
      encoderLeft(other.encoderLeft), encoderRight(other.encoderRight),
      encoderBack(other.encoderBack), gps(other.gps),
      leftReversed(other.leftReversed), rightReversed(other.rightReversed),
      backReversed(other.backReversed)
#if GYRO_ENABLED
      , gyroscope(other.gyroscope)
#endif
{ resetInitial(); }

Pose Odometry::getPose() {
  pose_mutex.take(TIMEOUT_MAX);
  const Pose copy = currentPose;
  pose_mutex.give();
  return copy;
}
double Odometry::getX() { return getPose().x; }
double Odometry::getY() { return getPose().y; }
double Odometry::getDegrees() { return getPose().theta; }
double Odometry::getRadians() { return getDegrees() * M_PI / 180.0; }
Vector Odometry::getPosition() {
  const Pose p = getPose();
  return Vector().SetPosition(p.x, p.y);
}

bool Odometry::hasFreshPose() {
  pose_mutex.take(TIMEOUT_MAX);
  const bool fresh = poseSource != 0 &&
                     pros::millis() - lastEstimateMs <= kPoseTimeoutMs;
  pose_mutex.give();
  return fresh;
}

bool Odometry::getFreshPose(Pose& pose, std::uint32_t& estimateMs, std::uint32_t timeoutMs) {
  if (!pose_mutex.take(timeoutMs)) return false;
  const bool fresh = poseSource != 0 &&
                     pros::millis() - lastEstimateMs <= kPoseTimeoutMs;
  if (fresh) {
    pose = currentPose;
    estimateMs = lastEstimateMs;
  }
  pose_mutex.give();
  return fresh;
}

bool Odometry::hasFreshOtos() {
  pose_mutex.take(TIMEOUT_MAX);
  const bool fresh = hasPacket && pros::millis() - lastPacketMs <= kPoseTimeoutMs;
  pose_mutex.give();
  return fresh;
}

int Odometry::getPoseSource() {
  pose_mutex.take(TIMEOUT_MAX);
  const int source = pros::millis() - lastEstimateMs <= kPoseTimeoutMs ?
                     poseSource : 0;
  pose_mutex.give();
  return source;
}

void Odometry::setDriveMotorGroups(pros::MotorGroup* left,
                                   pros::MotorGroup* right) {
  const std::lock_guard lock(pose_mutex);
  driveMotors = {left, right};
  holonomicLayout.reset();
  pendingOtosFallback.reset();
  hasMotorSample = false;
}

void Odometry::setDriveMotorGroups(HolonomicLayout layout, pros::MotorGroup* frontLeft,
                                   pros::MotorGroup* frontRight, pros::MotorGroup* backLeft,
                                   pros::MotorGroup* backRight) {
  const std::lock_guard lock(pose_mutex);
  driveMotors = {frontLeft, frontRight, backLeft, backRight};
  holonomicLayout = layout;
  pendingOtosFallback.reset();
  for (std::size_t corner = 0; corner < driveMotors.size(); ++corner) {
    const auto* group = driveMotors[corner];
    const int count = group ? group->size() : 0;
    previousMotorRotations[corner].resize(count > 0 ? count : 0);
  }
  hasMotorSample = false;
}

void Odometry::resetMotorBaselines(const std::function<void()>& resetEncoders) {
  const std::lock_guard lock(pose_mutex);
  hasMotorSample = false;
  if (resetEncoders) resetEncoders();
}

bool Odometry::holonomicMotorDelta(double& forward, double& right, double& heading) {
  std::array<double, 4> travel{};
  const bool hadBaseline = hasMotorSample;
  hasMotorSample = false;
  for (std::size_t corner = 0; corner < driveMotors.size(); ++corner) {
    if (!holonomicWheelTravel(driveMotors[corner], previousMotorRotations[corner],
                              hadBaseline, travel[corner])) return false;
  }
  hasMotorSample = true;
  if (!hadBaseline) return false;

  const auto [fl, fr, bl, br] = travel;
  constexpr double kProjection45 = 0.7071067811865476;
  const double projection = *holonomicLayout == HolonomicLayout::XDrive ? kProjection45 : 1.0;
  // The yaw contribution combines half the width and half the length.
  // XDrive projects that contribution onto the 45-degree wheel direction.
  const double turnArm = (DRIVE_WIDTH + DRIVE_LENGTH) / 2.0 * projection;
  forward = (fl + fr + bl + br) / (4.0 * projection);
  right = (fl - fr - bl + br) / (4.0 * projection);
  heading = (fl - fr + bl - br) / (4.0 * turnArm) * 180.0 / M_PI;
  return true;
}

bool Odometry::isImuFusing() {
  bool active;
  return tryGetImuFusing(active, TIMEOUT_MAX) && active;
}

bool Odometry::tryGetImuFusing(bool& active, std::uint32_t timeoutMs) {
  if (!pose_mutex.take(timeoutMs)) return false;
  active = poseSource != 0 && imuFusing && pros::millis() - lastEstimateMs <= kPoseTimeoutMs;
  pose_mutex.give();
  return true;
}

double Odometry::getOtosDegrees() {
  pose_mutex.take(TIMEOUT_MAX);
  const double heading = hasRawPose && !hasPacket ? PROS_ERR_F :
                         fieldOrigin.theta + rawPose.theta - rawOrigin.theta;
  pose_mutex.give();
  return heading;
}

void Odometry::SetPosition(double x, double y) {
  const Pose p = getPose();
  resetCurrent(x, y, p.theta);
}
void Odometry::setDegrees(double degrees) {
  const Pose p = getPose();
  resetCurrent(p.x, p.y, degrees);
}
void Odometry::setRadians(double radians) { setDegrees(radians * 180.0 / M_PI); }

void Odometry::resetCurrent(double x, double y, double theta) {
  pose_mutex.take(TIMEOUT_MAX);
  resetEstimate(Pose(x, y, theta));
  pose_mutex.give();
}

// Called with pose_mutex held.
void Odometry::resetEstimate(const Pose& pose) {
  // Pose readers already hold pose_mutex. Serialize frame changes with path writes only.
  const std::lock_guard lock(originMutex);
  ++originRevision;
  fieldOrigin = pose;
  rawOrigin = rawPose;
  originPending = !hasPacket;
  currentPose = fieldOrigin;
  headingFusion.reset(pose.theta);
  fallbackHeading = 0.0;
  pendingOtosFallback.reset();
  sparkConsumed = false;
  wasSparkFresh = false;
  hasTrackingSample = false;
  hadBackSample = false;
  hasMotorSample = false;
  poseSource = 0;
  imuFusing = false;
}

void Odometry::resetInitial() {
  resetCurrent(INITIAL_ODOMETRY_X, INITIAL_ODOMETRY_Y, INITIAL_ODOMETRY_THETA);
}

void Odometry::invalidateOtos() {
  pose_mutex.take(TIMEOUT_MAX);
  hasPacket = false;
  wasSparkFresh = false;
  if (poseSource == 3) poseSource = 0;
  if (poseSource == 4) poseSource = 2;
  pose_mutex.give();
}

void Odometry::acceptPose(const Pose& raw, const std::optional<Pose>& newOrigin) {
  pose_mutex.take(TIMEOUT_MAX);
  Pose continuous = raw;
  if (!newOrigin && hasRawPose) {
    continuous.theta += 360.0 * std::round((rawPose.theta - raw.theta) / 360.0);
  }
  rawPose = continuous;
  hasRawPose = true;
  sparkConsumed = false;
  const std::uint32_t nowMs = pros::millis();
  // A packet gap can cross the timeout between two update ticks.
  if (holonomicLayout && hasPacket && nowMs - lastPacketMs > kPoseTimeoutMs) {
    wasSparkFresh = false;
  }
  lastPacketMs = nowMs;
  hasPacket = true;
  if (newOrigin) {
    resetEstimate(*newOrigin);
    lastEstimateMs = lastPacketMs;
    poseSource = 3;
  } else if (originPending) {
    rawOrigin = continuous;
    originPending = false;
  }
  pose_mutex.give();
}

void Odometry::initialize() {
  // Constructors and pose setters establish the field pose before startup.
#if GYRO_ENABLED
  // Keep the robot still during the V5 IMU's approximately two-second calibration.
  gyroscope.reset(true);
#endif
  coprocessor::setOtosHandler(
      [](void* context, const std::optional<coprocessor::OtosMeasurement>& measurement,
         const std::optional<coprocessor::OtosMeasurement>& newOrigin) {
        auto& odometry = *static_cast<Odometry*>(context);
        if (measurement) {
          std::optional<Pose> origin;
          if (newOrigin) origin.emplace(newOrigin->xInches, newOrigin->yInches,
                                        newOrigin->headingDegrees);
          odometry.acceptPose(Pose(measurement->xInches, measurement->yInches,
                                   measurement->headingDegrees), origin);
        } else {
          odometry.invalidateOtos();
        }
      },
      this);
  while (true) {
    update();
    pros::delay(20);
  }
}

void Odometry::update() {
  double left = 0, right = 0, back = 0;
  const bool leftValid = rotationInches(encoderLeft, leftReversed, left);
  const bool rightValid = rotationInches(encoderRight, rightReversed, right);
  const bool backValid = rotationInches(encoderBack, backReversed, back);
#if GYRO_ENABLED
  const bool calibrating = gyroscope.is_calibrating();
  const double imuRotation = calibrating ? 0.0 : gyroscope.get_rotation();
  const bool imuValid = !calibrating && std::isfinite(imuRotation);
#else
  const double imuRotation = 0.0;
  const bool imuValid = false;
#endif
  const std::lock_guard lock(pose_mutex);
  double motorLeft = 0, motorRight = 0;
  const bool motorLeftValid = !holonomicLayout && motorDegrees(driveMotors[0], motorLeft);
  const bool motorRightValid = !holonomicLayout && motorDegrees(driveMotors[1], motorRight);
  const std::uint32_t nowMs = pros::millis();
  const bool trackingValid = leftValid && rightValid;
  const bool sparkFresh = hasPacket && nowMs - lastPacketMs <= kPoseTimeoutMs;
  const bool holonomicFallback = holonomicLayout && !sparkFresh;
  bool trackingAccepted = false;
  bool motorsAccepted = false;
  bool backAccepted = false;
  double trackForward = 0, trackRight = 0, trackHeading = 0;
  double motorForward = 0, motorRightward = 0, motorHeading = 0;
  double sparkX = 0, sparkY = 0, sparkHeading = 0;

  if (trackingValid) {
    if (hasTrackingSample) {
      const double dLeft = left - previousLeft;
      const double dRight = right - previousRight;
      if (std::abs(dLeft) <= kMaximumWheelStepInches &&
          std::abs(dRight) <= kMaximumWheelStepInches) {
        trackingAccepted = true;
        trackForward = (dLeft + dRight) / 2.0;
        trackHeading = (dLeft - dRight) /
                       (DISTANCE_LEFT_TRACKING_WHEEL_CENTER +
                        DISTANCE_RIGHT_TRACKING_WHEEL_CENTER) * 180.0 / M_PI;
      }
    }
    previousLeft = left;
    previousRight = right;
    hasTrackingSample = true;
  } else {
    hasTrackingSample = false;
  }

  if (trackingValid || holonomicLayout) {
    if ((trackingAccepted || holonomicLayout) && backValid && hadBackSample &&
        std::abs(back - previousBack) <= kMaximumWheelStepInches) {
      backAccepted = true;
      trackRight = back - previousBack;
    }
    previousBack = back;
    hadBackSample = backValid;
  } else {
    hadBackSample = false;
  }

  if (holonomicLayout) {
    if (nowMs - lastHolonomicSampleMs > kPoseTimeoutMs) hasMotorSample = false;
    lastHolonomicSampleMs = nowMs;
    motorsAccepted = holonomicMotorDelta(motorForward, motorRightward, motorHeading);
  } else if (motorLeftValid && motorRightValid) {
    if (hasMotorSample) {
      const double inchesPerDegree = kWheelInchesPerMotorRevolution / 360.0;
      const double dLeft = (motorLeft - previousMotorLeft) * inchesPerDegree;
      const double dRight = (motorRight - previousMotorRight) * inchesPerDegree;
      if (std::abs(dLeft) <= kMaximumWheelStepInches &&
          std::abs(dRight) <= kMaximumWheelStepInches) {
        motorsAccepted = true;
        motorForward = (dLeft + dRight) / 2.0;
        motorHeading = (dLeft - dRight) / DRIVE_WIDTH * 180.0 / M_PI;
      }
    }
    previousMotorLeft = motorLeft;
    previousMotorRight = motorRight;
    hasMotorSample = true;
  } else {
    hasMotorSample = false;
  }

  // Keep holonomic motor baselines current while OTOS owns the estimate.
  const bool useMotorDelta = motorsAccepted && (!holonomicLayout || holonomicFallback);
  // Left/right tracking pods measure forward travel and yaw. Holonomic
  // fallback also needs a measured lateral delta to publish a fresh pose.
  const bool useTrackingPosition = trackingAccepted &&
      (!holonomicFallback || backAccepted || useMotorDelta);
  const auto fieldDelta = [&](bool useMotors, double previousHeading, double heading) {
    const double forward = trackingAccepted ? trackForward : motorForward;
    double lateral = useMotors ? motorRightward : 0.0;
    if (backAccepted) {
      lateral = trackRight + (heading - previousHeading) * M_PI / 180.0 *
                             DISTANCE_BACK_TRACKING_WHEEL_CENTER;
    }
    const double middleHeading = (previousHeading + heading) * M_PI / 360.0;
    return Pose(forward * std::cos(middleHeading) - lateral * std::sin(middleHeading),
                forward * std::sin(middleHeading) + lateral * std::cos(middleHeading));
  };

  // Rebase OTOS to the current pose after a source switch.
  if ((poseSource == 4 && !trackingAccepted) ||
      (poseSource == 3 && trackingAccepted)) wasSparkFresh = false;
  const bool newSpark = sparkFresh && !sparkConsumed;
  const bool sparkRebased = newSpark && !wasSparkFresh;

  if (newSpark) {
    const double angle = (fieldOrigin.theta - rawOrigin.theta) * M_PI / 180.0;
    const double dx = rawPose.x - rawOrigin.x;
    const double dy = rawPose.y - rawOrigin.y;
    sparkX = fieldOrigin.x + dx * std::cos(angle) - dy * std::sin(angle);
    sparkY = fieldOrigin.y + dx * std::sin(angle) + dy * std::cos(angle);
    if (!wasSparkFresh) {
      sparkOffsetX = currentPose.x - sparkX;
      sparkOffsetY = currentPose.y - sparkY;
    } else {
      sparkHeading = rawPose.theta - previousSparkHeading;
    }
    previousSparkHeading = rawPose.theta;
    sparkConsumed = true;
  }
  if (!sparkFresh) wasSparkFresh = false;
  else if (newSpark) wasSparkFresh = true;

  bool handoffHadGap = false;
  if (!sparkFresh && pendingOtosFallback) {
    // This estimate ends at the previous sample. The current delta is applied below.
    currentPose = pendingOtosFallback->pose;
    headingFusion = pendingOtosFallback->headingFusion;
    fallbackHeading = pendingOtosFallback->wheelHeading;
    handoffHadGap = pendingOtosFallback->hadGap;
    pendingOtosFallback.reset();
  }

  const double fallbackDelta = trackingAccepted ? trackHeading :
                               useMotorDelta ? motorHeading : sparkHeading;
  fallbackHeading += fallbackDelta;
  const double dt = lastEstimateMs ? (nowMs - lastEstimateMs) / 1000.0 : 0.02;
  const double previousHeading = currentPose.theta;
  const double heading = headingFusion.update(fallbackHeading, imuRotation,
                                              imuValid, dt);
  imuFusing = headingFusion.usingImu();

  Pose driveDelta;
  if (useTrackingPosition || useMotorDelta) {
    driveDelta = fieldDelta(useMotorDelta, previousHeading, heading);
  }
  if (useTrackingPosition) {
    currentPose += driveDelta;
    if (sparkFresh && newSpark && !sparkRebased) {
      const double errorX = sparkX + sparkOffsetX - currentPose.x;
      const double errorY = sparkY + sparkOffsetY - currentPose.y;
      if (std::hypot(errorX, errorY) <= kMaximumSparkDisagreementInches) {
        currentPose.x += kSparkPositionWeight * errorX;
        currentPose.y += kSparkPositionWeight * errorY;
      } else {
        sparkOffsetX -= errorX;
        sparkOffsetY -= errorY;
      }
    }
    poseSource = sparkFresh ? 4 : 2;
  } else if (sparkFresh) {
    if (useMotorDelta) {
      currentPose += driveDelta;
    }
    if (newSpark && !sparkRebased) {
      const double correction = useMotorDelta ? kSparkPositionWeight : 1.0;
      currentPose.x += correction * (sparkX + sparkOffsetX - currentPose.x);
      currentPose.y += correction * (sparkY + sparkOffsetY - currentPose.y);
    }
    poseSource = 3;
  } else if (useMotorDelta) {
    currentPose += driveDelta;
    poseSource = backAccepted ? 2 : 1;
  } else {
    poseSource = 0;
  }
  currentPose.theta = heading;
  if (handoffHadGap) poseSource = 0;
  if (poseSource != 0 && (useTrackingPosition || useMotorDelta || newSpark)) {
    lastEstimateMs = nowMs;
  }

  if (holonomicLayout && newSpark) {
    // The packet covers earlier motion. Start the pending estimate at this pose.
    pendingOtosFallback = PendingOtosFallback{currentPose, headingFusion, fallbackHeading};
  } else if (pendingOtosFallback) {
    auto& pending = *pendingOtosFallback;
    pending.wheelHeading += trackingAccepted ? trackHeading : motorHeading;
    const double pendingHeading = pending.headingFusion.update(pending.wheelHeading,
                                                               imuRotation, imuValid, dt);
    if (motorsAccepted || (trackingAccepted && backAccepted)) {
      pending.pose += fieldDelta(motorsAccepted, pending.pose.theta, pendingHeading);
    } else {
      // Keep any tracking movement already published during this interval.
      pending.pose += driveDelta;
      pending.hadGap = true;
    }
    pending.pose.theta = pendingHeading;
  }
}
Vector Odometry::gpsPosition() { return getPosition(); }
void Odometry::debug() {
  while (true) {
    const Pose p = getPose();
    pros::lcd::print(0, "Pose X %.2f Y %.2f H %.2f", p.x, p.y, p.theta);
    pros::lcd::print(1, "Pose source %d OTOS %d", getPoseSource(), hasFreshOtos());
    pros::lcd::print(2, "V5 IMU heading %s", isImuFusing() ? "on" : "off");
    pros::delay(50);
  }
}
}  // namespace aon
