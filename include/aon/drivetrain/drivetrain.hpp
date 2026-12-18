#pragma once

#include <atomic>
#include "pros/motors.hpp"
#include "../odometry/odometry.hpp"
#include "../controls/heading-correction.hpp"
#include "../controls/smart_motor.hpp"
#include "../controls/pid/pid.hpp"
#include "../controls/s-curve-profile.hpp"
#include "../math/timer.hpp"
#include "../controls/pure-pursuit.hpp"
#include <cfloat>


namespace aon {


class Drivetrain {
  public:

  /// @brief This struct holds the factors by which inputs will be scaled when driving during `turbo` and `!turbo` states
  struct SpeedFactors {
    double forwardNoTurbo = 0.5;
    double sidewaysNoTurbo = 0.5;
    double turnNoTurbo = 0.5;

    double forwardTurbo = 1;
    double sidewaysTurbo = 1;
    double turnTurbo = 1;

    SpeedFactors(
      double forwardNoTurbo = 0.5,
      double sidewaysNoTurbo = 0.5,
      double turnNoTurbo = 0.5,
      double forwardTurbo = 1,
      double sidewaysTurbo = 1,
      double turnTurbo = 1
    ) : forwardNoTurbo(forwardNoTurbo),
        sidewaysNoTurbo(sidewaysNoTurbo),
        turnNoTurbo(turnNoTurbo),
        forwardTurbo(forwardTurbo),
        sidewaysTurbo(sidewaysTurbo),
        turnTurbo(turnTurbo) {}
  };

  protected:

  std::unique_ptr<Odometry> odometry;
  bool turbo = false;

  /// @brief This applies only while using curvature drive to allow for turning without forward motion. Any forward motion below this will cause curvature drive to behave like arcade.
  static constexpr double QUICK_TURN_THRESHOLD = 0.05 * MAX_RPM;

  SpeedFactors speedFactors;

  std::unique_ptr<MotionProfile> xProfile;
  std::unique_ptr<MotionProfile> yProfile;
  std::unique_ptr<MotionProfile> thetaProfile;
  

  Drivetrain(Pose pose, std::unique_ptr<Odometry> odom, SpeedFactors speedFactors, 
             std::unique_ptr<MotionProfile> xProfile, std::unique_ptr<MotionProfile> yProfile, std::unique_ptr<MotionProfile> thetaProfile): 
             odometry(std::move(odom)), speedFactors(speedFactors),
             xProfile(std::move(xProfile)), yProfile(std::move(yProfile)), thetaProfile(std::move(thetaProfile)) { setPose(pose); }
  public:
  
  enum DriveMode {
    TANK,
    ARCADE,
    SPLIT_ARCADE,
    CURVATURE,
    SPLIT_CURVATURE,
    HOLONOMIC,
  };

  public:

  // Cancellation of movement
  static inline std::atomic<bool> cancelRequested{false};
  static void requestCancel() { cancelRequested.store(true); }
  static void clearCancel() { cancelRequested.store(false); }
  static bool isCancelled() { return cancelRequested.load() || pros::competition::is_disabled(); }

  // Arrival tolerances (inches)
  // This value is to be passed to pure persuit
  static constexpr double FOLLOW_ARRIVAL_TOLERANCE_INCHES = 2.5;
  // Placeholder value
  static constexpr double GO_TO_POSE_ARRIVAL_TOLERANCE_INCHES = 0.5;

  static bool isFinitePose(const Pose& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta);
  }

  /// Saturating double -> uint32 milliseconds. NaN and negatives give 0; huge values give UINT32_MAX.
  static std::uint32_t toTimeoutMs(double ms) {
    if (!(ms > 0.0)) return 0;
    if (ms >= static_cast<double>(UINT32_MAX)) return UINT32_MAX;
    return static_cast<std::uint32_t>(ms);
  }

  protected:

  struct HeadingIo{
    Drivetrain& drive;
    std::uint32_t nowMs() { return pros::millis(); }
    
    // One lock: value, validity and stamp describe the same sample.
    HeadingSample headingSample() {
      const Odometry::HeadingSample s = drive.odometry->getHeadingSample();
      HeadingSample out;
      out.degrees = s.degrees;
      out.valid = s.valid;
      out.stampMs = s.stampMs;
      return out;
    }

    void rotate(double rpm) { drive.rotate(rpm); }
    void stop() { drive.stop(); }
    bool cancelled() { return Drivetrain::isCancelled(); }
    void delayMs(std::uint32_t ms) { pros::delay(ms); }
  };

  public:

  /// @brief Turns to targetDeg after a movement, only if that movement succeded.
  HeadingResult correctHeading(double targetDeg, const HeadingCorrectionConfig& cfg, MovementStatus prior) {
    HeadingIo io{*this};
    return aon::correctHeading(targetDeg, cfg, io, prior);
  }

  public:
    /// Result of a movement followed by an explicit final-heading correction.
  struct AlignedMove {
    MovementStatus movement;
    HeadingResult heading;
    /// True only if the robot arrived AND the heading settled.
    bool ok() const { return movement == MovementStatus::SUCCESS && heading == HeadingResult::SUCCESS; }
  };

  /// Follows `path`, then (only if arrival was verified) aligns to the path's final heading.
  /// An invalid `cfg` is reported as INVALID_PARAMS after the move, not before it.
  AlignedMove followAndAlign(const std::vector<Pose>& path, const HeadingCorrectionConfig& cfg) {
    for (const Pose& p : path) {
      if (!isFinitePose(p)) { stop(); return {MovementStatus::INVALID_TARGET, HeadingResult::SKIPPED}; }
    }
    const MovementStatus movement = follow(path);
    const double target = path.empty() ? 0.0 : path.back().theta;   // unused if the movement failed
    return {movement, correctHeading(target, cfg, movement)};
  }

  AlignedMove goToPoseAndAlign(const Pose& pose, const HeadingCorrectionConfig& cfg) {
    if (!isFinitePose(pose)) { stop(); return {MovementStatus::INVALID_TARGET, HeadingResult::SKIPPED}; }
    const MovementStatus movement = goToPose(pose);
    return {movement, correctHeading(pose.theta, cfg, movement)};
  }

  public:

  // TODO: move all implementations to a dedicated cpp file

  /// @brief Starts the underlying odometry thread
  void initialize() { this->odometry->initialize(); }

  Pose getPose() { return this->odometry->getPose(); }
  double getX() { return this->odometry->getX(); }
  double getY() { return this->odometry->getY(); }
  double getTheta() { return this->odometry->getDegrees(); }

  void setPose(Pose p) { odometry->resetCurrent(p.x, p.y, p.theta); }
  void setX(double x) { odometry->SetPosition(x, getY()); }
  void setY(double y) { odometry->SetPosition(getX(), y); }
  void setTheta(double theta) { odometry->setDegrees(theta); }

  bool hasFreshPose() { return odometry && odometry->hasFreshPose(); }
  bool hasFreshOtos() { return odometry && odometry->hasFreshOtos(); }
  int getPoseSource() { return odometry ? odometry->getPoseSource() : 0; }
  bool isImuFusing() { return odometry && odometry->isImuFusing(); }

  /// @return The OTOS heading, or PROS_ERR_F if odometry is unavailable.
  double getOtosTheta() { return odometry ? odometry->getOtosDegrees() : PROS_ERR_F; }

  void resetPose(double x = 0.0, double y = 0.0, double theta = 0.0) {
    this->odometry->resetCurrent(x, y, theta);
  }


  bool isTurbo() { return this->turbo; }
  void setTurbo(bool turbo) { this->turbo = turbo; }
  void toggleTurbo() { this->turbo = !this->turbo; }

  /// @brief Moves all motors the same `rpm` to move forward
  /// @param rpm The speed in which to move all motors in \b rpm
  /// @param delay The amount of milliseconds between activation and deactivation, a delay of 0 will never deactivate the motors
  void motors(const double &rpm = MAX_RPM, const int& delay = 0) {
    this->tank(rpm, rpm);
    if(delay == 0) return;
    pros::delay(delay);
    this->stop();
  }

  /// @brief Moves all motors the same `rpm` to move sideways
  /// @param rpm The speed in which to move all motors in \b rpm
  /// @param delay The amount of milliseconds between activation and deactivation, a delay of 0 will never deactivate the motors
  virtual void sideways(const double &rpm = MAX_RPM, const int& delay = 0) {}

  /// @brief Moves all motors the same `rpm` to rotate clockwise
  /// @param rpm The speed in which to move all motors in \b rpm
  /// @param delay The amount of milliseconds between activation and deactivation, a delay of 0 will never deactivate the motors
  void rotate(const double &rpm = MAX_RPM, const int& delay = 0) {
    this->tank(rpm, -rpm);
    if(delay == 0) return;
    pros::delay(delay);
    this->stop();
  }

  /// @brief Drives the robot using tank control, mapping left and right inputs directly to each side of the drivetrain
  /// @param left The \b RPM to send to the left-side motors (positive is forward)
  /// @param right The \b RPM to send to the right-side motors (positive is forward)
  virtual void tank(const double &left, const double &right) = 0;

  /// @brief Drives the robot using arcade control, combining a forward and a turn input into left/right motor outputs
  /// @param forward The \b RPM to send to all motors for linear movement (positive is forward)
  /// @param turn The \b RPM to add/subtract from each side for rotational movement (positive is clockwise)
  void arcade(const double &forward, const double &turn) {
    double left = forward + turn;
    double right = forward - turn;

    // Normalize if either side exceeds MAX_RPM
    double maxVal = std::max(std::abs(left), std::abs(right));
    if (maxVal > MAX_RPM) {
      left  = (left  / maxVal) * MAX_RPM;
      right = (right / maxVal) * MAX_RPM;
    }

    this->tank(left, right);
  };

  /// @brief Drives the robot using curvature (cheesy drive) control, scaling the turn rate by the forward speed for smoother high-speed arcing
  /// @param forward The \b RPM to send to all motors for linear movement (positive is forward)
  /// @param turn The curvature input used to scale the rotational output relative to forward speed (positive is clockwise)
  void curvature(const double &forward, const double &turn) {
    bool quickTurn = std::abs(forward) < QUICK_TURN_THRESHOLD;

    double left, right;
    if (quickTurn) {
      // Fall back to arcade-style turning in place
      left  = forward + turn;
      right = forward - turn;
    } else {
      left  = forward + std::abs(forward) * turn;
      right = forward - std::abs(forward) * turn;
    }

    // Normalize if either side exceeds MAX_RPM
    double maxVal = std::max(std::abs(left), std::abs(right));
    if (maxVal > MAX_RPM) {
      left  = (left  / maxVal) * MAX_RPM;
      right = (right / maxVal) * MAX_RPM;
    }

    this->tank(left, right);
  };

  /// @brief Drives a holonomic (e.g. mecanum or X-drive) robot with independent forward, sideways, and rotational control
  /// @param forward The \b RPM to send to all motors for linear forward/backward movement (positive is forward)
  /// @param sideways The \b RPM to send to all motors for lateral strafe movement (positive is rightward)
  /// @param turn The \b RPM to send to all motors for rotational movement (positive is clockwise)
  virtual void holonomic(const double &forward, const double &sideways, const double &turn) {
    this->arcade(forward, turn);
    this->sideways(sideways);
  };

  /// @brief Drives the robot in the direction of the left joystick while turning it with the right joystick
  /// @param leftX The value of the left joystick on the x-axis in the range [-1, 1]
  /// @param leftY The value of the left joystick on the y-axis in the range [-1, 1]
  /// @param rightX The value of the right joystick on the x-axis in the range [-1, 1]
  /// @param rightY The value of the right joystick on the y-axis in the range [-1, 1]
  void drive(double leftX, double leftY, double rightX, double rightY, DriveMode mode = HOLONOMIC) {
    double left, right, forward, sideways, turn;

    // Determine movement scaling factors depending on turbo status
    double forwardFactor = this->isTurbo() ? speedFactors.forwardTurbo : speedFactors.forwardNoTurbo;
    double sidewaysFactor = this->isTurbo() ? speedFactors.sidewaysTurbo : speedFactors.sidewaysNoTurbo;
    double turnFactor = this->isTurbo() ? speedFactors.turnTurbo : speedFactors.turnNoTurbo;

    switch (mode) {
      case TANK:
        left = applySpeed(leftY, forwardFactor);
        right = applySpeed(rightY, forwardFactor);

        this->tank(left, right);
        break;

      case ARCADE:
        forward = applySpeed(leftY, forwardFactor);
        turn = applySpeed(leftX, turnFactor);

        this->arcade(forward, turn);
        break;

      case SPLIT_ARCADE:
        forward = applySpeed(leftY, forwardFactor);
        turn = applySpeed(rightX, turnFactor);

        this->arcade(forward, turn);
        break;

      case CURVATURE:
        forward = applySpeed(leftY, forwardFactor);
        turn = applySpeed(leftX, turnFactor);

        this->curvature(forward, turn);
        break;

      case SPLIT_CURVATURE:
        forward = applySpeed(leftY, forwardFactor);
        turn = applySpeed(rightX, turnFactor);

        this->curvature(forward, turn);
        break;

      case HOLONOMIC:
        forward = applySpeed(leftY, forwardFactor);
        sideways = applySpeed(leftX, sidewaysFactor);
        turn = applySpeed(rightX, turnFactor);

        this->holonomic(forward, sideways, turn);
        break;

      default:
        left = applySpeed(leftY, forwardFactor);
        right = applySpeed(rightY, forwardFactor);

        this->tank(left, right);
        break;
    }
  }

  /// @brief Stops all motors
  virtual void stop() { this->motors(0); }

  /// @brief Configures the general settings for the motors
  /// @param brakeMode The braking paradigm we will use, usually `holding` for
  /// auton and `brake` for drivers
  /// @param gearset The gearbox the physical motors contain, they MUST be all
  /// the same
  /// @param slew The slew rate for the motors, if 0, slew rate is `inf`
  void configure(pros::MotorBrake brakeMode, pros::MotorGears gearset, double slew) {
    this->setBrakeMode(brakeMode);
    this->setGearset(gearset);
    this->setEncoderUnits(pros::MotorEncoderUnits::degrees);

    if(brakeMode == pros::MotorBrake::hold){
      this->setSlewRate(0);
    } else {
      this->setSlewRate(slew);
    }
  }

  /// @brief Moves the robot back and forth a set amount of times
  /// @param count The amount of jiggles to do
  /// @param rpm The revolutions per minute at which to do the jiggles
  /// @param delay The time each jiggle lasts
  void jiggle(int count = 3, double rpm = 125, int delay = 225){
    while(count--) {
      this->motors(rpm, delay);
      this->motors(-rpm, delay);
    }
  }

  /// @brief Sets the brake mode for all motors of the drivetrain
  /// @param brakeMode The new brake mode for the drivetrain
  virtual void setBrakeMode(pros::MotorBrake brakeMode) = 0;

  /// @brief Sets the gearset for all motors of the drivetrain
  /// @param gearset The new gearset for the drivetrain
  virtual void setGearset(pros::MotorGears gearset) = 0;

  /// @brief Sets the units for all encoders of the motors of the drivetrain
  /// @param units The new units for the drivetrain
  virtual void setEncoderUnits(pros::MotorEncoderUnits units) = 0;

  /// @brief Sets the slew rate for all motors of the drivetrain
  /// @param slew The new slew rate for the drivetrain
  virtual void setSlewRate(double slew) = 0;

  /// @brief Calculates average RPM forward
  /// @return The RPM of the motors with respect to the front of the robot
  virtual double getRPM() = 0;

  /// @brief Moves the robot a given distance (default forward)
  /// @param pid The PID used for the driving
  /// @param dist The distance to be moved in \b inches
  /// @param MAX_REVS The maximum RPM to send to the movement
  void drivePID(PID pid = PID(0.02, 0, 0), double dist = TILE_WIDTH, const double &MAX_REVS = 100.0) {
    if (!hasFreshPose() || dist == 0) { stop(); return; }
    const int sign = dist / abs(dist);  // Getting the direction of the movement
    dist = abs(dist);                   // Setting the magnitude to positive
    pid.Reset();
    
    Vector initialPos = odometry->getPosition();

    const double timeLimit = math::estimateTimetoTarget(dist, MAX_REVS);
    const double start_time = pros::micros() / 1E6;
    #define time (pros::micros() / 1E6) - start_time  // every time the variable is called it is recalculated automatically

    while ((odometry->getPosition() - initialPos).GetMagnitude() < dist &&
           time < 3 * timeLimit) {
      if (!hasFreshPose()) { stop(); break; }
      double currentDisplacement = (odometry->getPosition() - initialPos).GetMagnitude();
      double output = pid.Output(dist, currentDisplacement);

      pros::lcd::print(0, "Time Limit %.2f", timeLimit);
      pros::lcd::print(1, "Time: %.2f", time);
      pros::lcd::print(2, "Odometry Displacement %.2f", currentDisplacement);

      this->motors(sign * std::clamp(output * MAX_RPM, -MAX_REVS, MAX_REVS));
      pros::delay(10);
    }

    // Stop the motors
    this->stop();

    #undef time
  }

  /// @brief Turns the robot by a given angle (default clockwise)
  /// @param pid The PID to be used for the turn
  /// @param angle The angle to make the robot turn in \b degrees
  /// @param MAX_REVS The maximum RPM to send to the movement
  void turnPID(PID pid = PID(0.002, 0, 0), double angle = 90, const double &MAX_REVS = 50.0) {
    if (!hasFreshPose() || angle == 0) { stop(); return; }
    pid.Reset();
    const double startAngle = odometry->getDegrees();  // Angle relative to the start
    
    double timeLimit = math::getTimetoTurnDeg(std::abs(angle));

    const double startTime = pros::micros() / 1E6;
    #define time (pros::micros() / 1E6) - startTime

    while (time < 3 * timeLimit) {
      if (!hasFreshPose()) { stop(); break; }

      double traveledAngle = odometry->getDegrees() - startAngle;
      if (std::abs(angle - traveledAngle) < 1.5) break;
      
      double output = pid.Output(angle, traveledAngle);

      pros::lcd::print(0, "Time Limit %.2f", timeLimit);
      pros::lcd::print(1, "Time: %.2f", time);
      pros::lcd::print(2, "Gyroscope Displacement %.2f", traveledAngle);
      
      // Taking clockwise rotation as positive (to change this just flip the negative on the sign below)
      this->rotate(std::clamp(output * MAX_RPM, -MAX_REVS, MAX_REVS));

      pros::delay(10);
    }

    this->stop();

    #undef time
  }

  /// @brief S-graph motion profile for linear movement
  /// @param dist The distance to be moved in \b inches, positive values will move forward and negative values backwards
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  /// @return SUCCESS only if the robot covered `dist` before the deadline; otherwise TIMEOUT, CANCELLED, POSE_LOST or INVALID_TARGET.
  MovementStatus driveProfiled(double dist = TILE_WIDTH, bool settle = true) {
    if (!std::isfinite(dist)) { stop(); return MovementStatus::INVALID_TARGET; }
    if (isCancelled()) { stop(); return MovementStatus::CANCELLED; }
    if (!hasFreshPose()) { stop(); return MovementStatus::POSE_LOST; }
    if (dist == 0) {
      if (settle) stop();
      return MovementStatus::SUCCESS;   // nothing to move
    }

    const int sign = dist < 0 ? -1 : 1;  // Direction of the movement
    dist = std::fabs(dist);              // Setting the magnitude to positive

    // Timeout determined experimentally
    Timer timer;
    timer.start(toTimeoutMs((dist / 3.0) * 1E3));

    double dt = 0.02;                    // (s)
    double currVelocity = 0;
    double traveledDist = 0;
    Vector startPos = odometry->getPosition();

    double now = pros::micros() / 1E6;
    double lastTime = now;

    this->yProfile->setVelocity(this->getRPM());
    this->yProfile->setFinalVelocity(settle ? 0 : 100);

    MovementStatus status = MovementStatus::STALLED;
    while (true) {
      if (isCancelled()) { status = MovementStatus::CANCELLED; break; }
      if (!hasFreshPose()) { status = MovementStatus::POSE_LOST; break; }
      const Pose currentPose = odometry->getPose();
      traveledDist = (Vector().SetPosition(currentPose.x, currentPose.y) - startPos).GetMagnitude();
      if (timer.isCompleted()) { status = MovementStatus::TIMEOUT; break; }   // deadline beats arrival

      const double remainingDist = dist - traveledDist;
      now = pros::micros() / 1E6;
      dt = now - lastTime;
      lastTime = now;

      // Debugging output
      pros::lcd::print(1, "Traveled %.2f / %.2f", traveledDist, dist);
      pros::c::controller_print(pros::controller_id_e_t::E_CONTROLLER_MASTER, 0, 0, "Trav %.2f / %.2f", traveledDist, dist);

      currVelocity = this->yProfile->update(remainingDist, dt);
      this->motors(sign * currVelocity);

      if (remainingDist <= 0) { status = MovementStatus::SUCCESS; break; }   // Overshoot prevention
      pros::delay(20);
    }

    // Any failure stops the robot, even when `settle` is false.
    if (settle || status != MovementStatus::SUCCESS) this->stop();
    return status;
  }

  /// @brief S-graph motion profile for linear movement
  /// @param dist The distance to be moved in \b inches, positive values will move right and negative values left
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  void strafeProfiled(double dist = TILE_WIDTH, bool settle = true) {
    if (!hasFreshPose()) { stop(); return; }
    if (dist == 0) {
      if (settle) stop();
      return;
    }

    const int sign = dist / abs(dist); // Getting the direction of the movement
    dist = abs(dist); // Setting the magnitude to positive

    // Timeout determined experimentally
    const uint32_t timeoutMs = (dist / 3.0) * 1E3;
    Timer timer;
    timer.start(timeoutMs);
    
    double dt = 0.02; // (s)
    double currVelocity = 0;
    double traveledDist = 0;
    Vector startPos = odometry->getPosition();

    double now = pros::micros() / 1E6;
    double lastTime = now;

    this->xProfile->setVelocity(this->getRPM());
    this->xProfile->setFinalVelocity(settle ? 0 : 100);

    while (traveledDist < dist && !timer.isCompleted()) {
      if (!hasFreshPose()) { stop(); return; }
      traveledDist = (odometry->getPosition() - startPos).GetMagnitude();

      double remainingDist = dist - traveledDist;
      now = pros::micros() / 1E6;
      dt = now - lastTime;
      lastTime = now;

      currVelocity = this->xProfile->update(remainingDist, dt);
      this->sideways(sign * currVelocity);

      if (remainingDist <= 0) { break; } // Overshoot prevention

      pros::delay(20);
    }

    if (settle) this->stop();
  }

  /// @brief S-graph motion profile for rotations
  /// @param angle The angle in \b degrees we wish to rotate the robot, positive is clockwise and negative is counter-clockwise
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  void turnProfiled(double angle = 90, bool settle = true) {
    if (!hasFreshPose()) { stop(); return; }
    if (angle == 0) {
      if (settle) stop();
      return;
    }

    const int sign = angle / abs(angle);  // Getting the direction of the movement
    angle = abs(angle);                   // Setting the magnitude to positive

    // Timeout determined experimentally
    const uint32_t timeoutMs = (std::sqrt(angle / 2)) * 1E3;
    Timer timer;
    timer.start(timeoutMs);

    const double circumference = DRIVE_WIDTH * M_PI;  // Of the robot's rotation, used in the condition to calculate the length of arc remaining
    double dt = 0.02;                     // (s)
    double currVelocity = 0;
    double currAngle;
    double traveledAngle = 0;

    double startAngle = odometry->getDegrees();

    double now;
    double lastTime = pros::micros() / 1E6;

    this->thetaProfile->setFinalVelocity(settle ? 0 : 50);

    while (traveledAngle < angle && !timer.isCompleted()) {
      if (!hasFreshPose()) { stop(); return; }
      currAngle = odometry->getDegrees();
      traveledAngle = abs(currAngle - startAngle);
      double remainingAngle = angle - traveledAngle;
      now = pros::micros() / 1E6;
      dt = now - lastTime;
      lastTime = now;
      
      // Debugging output
      pros::lcd::print(1, "Traveled: %.2f / %.2f", traveledAngle, angle);

      currVelocity = this->thetaProfile->update(circumference * (remainingAngle / 360.0), dt);
      this->rotate(sign * currVelocity);

      if (traveledAngle >= angle) { break; }  // Overshoot prevention

      pros::delay(20);
    }
    if (settle) this->stop();
  }

  /// @brief Moves the robot a given distance
  /// @param dist The distance to move in \b inches
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  /// @details A positive `dist` makes the robot go forward while a negative `dist` makes the robot go backwards
  MovementStatus move(const double &dist = TILE_WIDTH, bool settle = true) { // TODO: change this settle variable to a more direct `double finalVelocity = 0` or similar (ideally same concept just a better name)
    return driveProfiled(dist, settle);
  }

  AlignedMove moveAndAlign(double dist, double targetDeg, const HeadingCorrectionConfig& cfg) {
    if (!std::isfinite(dist) || !std::isfinite(targetDeg)) { stop(); return {MovementStatus::INVALID_TARGET, HeadingResult::SKIPPED}; }
    const MovementStatus movement = driveProfiled(dist, /*settle=*/true);   // must settle: a coasting robot can't be aligned
    return {movement, correctHeading(targetDeg, cfg, movement)};
  }

  AlignedMove moveAndAlign(double dist, const HeadingCorrectionConfig& cfg) {
    if (!hasFreshPose()) { stop(); return {MovementStatus::POSE_LOST, HeadingResult::SKIPPED}; }
    return moveAndAlign(dist, odometry->getDegrees(), cfg);
  }

  /// @brief Moves the robot a given distance
  /// @param dist The distance to move in \b inches
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  /// @details A positive `dist` makes the robot go right while a negative `dist` makes the robot go left
  void strafe(const double &dist = TILE_WIDTH, bool settle = true) { // TODO: add optional enum to pick which controller to use (for now just PID and MotionProfile available)
    strafeProfiled(dist, settle);
  }

  /// @brief Turn the robot a given angle (default is clockwise)
  /// @param angle The angle to turn in \b degrees
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  /// @details Clockwise is positive and counter-clockwise is negative
  void turn(const double &angle = 90, bool settle = true) {
    turnProfiled(angle, settle);
  }

  /// @brief Sets the max velocity for the drivetrains motion profile
  /// @param rpm The max velocity in \b RPM to pass to the motion profile
  void setMaxVelocity(const double &rpm) {
    this->yProfile->setMaxVelocity(rpm);
  }

  /// @brief Calculates the target velocity to send to the motors for smooth and
  /// precise movements using an S-curve profile.
  /// @param distance The remaining distance to the target in \b inches.
  /// @param dt The time elapsed since the last function call in \b seconds.
  /// @return The updated velocity in \b RPM.
  double updateProfile(const double &distance, const double &dt) {
    return this->yProfile->update(distance, dt);
  }

  /// @brief Makes the robot drive in an arc motion based on a given `radius`
  /// @param radius The radius of the arc of the motion in \b inches measured
  /// from the center of rotation of the robot to the reference point in the
  /// right when positive and in the left when negative
  /// @param speed The speed with which to drive in \b RPM (positive speed
  /// will go forward and negative speed will go backwards)
  /// @note A positive `radius` will cause a clockwise rotation, while a
  /// negative `radius` will cause a counter-clockwise rotation
  /// @see https://www.desmos.com/calculator/91cbd82e8b
  void driveInArc(double radius, const double &speed = 200) {
    if(radius == 0) return;
    const bool clockwise = radius > 0.0;
    radius = std::abs(radius);

    // Calculate wheel speeds based on center speed and arc geometry
    const double outerRatio =  (radius + (DRIVE_WIDTH / 2)) / radius;
    const double innerRatio = (radius - (DRIVE_WIDTH / 2)) / radius;
    const double outerSpeed = speed * outerRatio;
    const double innerSpeed = speed * innerRatio;

    double leftSpeed, rightSpeed;
    
    // Clockwise, more speed on the left
    if(clockwise) {
      leftSpeed = outerSpeed;
      rightSpeed = innerSpeed;
    }
    // Counter-clockwise, more speed on the right
    else {
      rightSpeed = outerSpeed;
      leftSpeed = innerSpeed;
    }

    this->tank(leftSpeed, rightSpeed);
  }

  /// @brief Makes the robot drive in an arc motion based on a given `radius`
  /// for a given `angle`
  /// @param radius The radius of the arc of the motion in \b inches measured
  /// from the center of rotation of the robot to the reference point in the
  /// right when positive and in the left when negative
  /// @param angle The angle of the arc we want to cover in \b degrees, a
  /// negative angle will cause the robot to go in reverse
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  /// @note A positive `radius` will cause a rotation with reference to a point
  /// to the right, while a negative `radius` will cause a rotation with
  /// reference to a point to the left
  /// @note A positive `angle` will cause a forward movement, while a negative
  /// `angle` will cause a backwards movement
  /// @see https://www.desmos.com/calculator/91cbd82e8b
  void driveAngleOfArc(const double &radius = DRIVE_WIDTH, const double &angle = 90, bool settle = true) {
    if (!hasFreshPose()) { stop(); return; }
    if (angle == 0) {
      if (settle) stop();
      return;
    }

    if (radius == 0) {
      turn(angle, settle);
      return;
    }
    const short sign = angle / std::abs(angle);
    const double distance = std::abs((2 * radius * M_PI) * (angle / 360));
    double midSpeed;
    double traveledDist = 0, remainingDist = distance;
    double dt = 0.02;
    double now = pros::micros() / 1E6;
    double lastTime = now;
    Pose previousPose = odometry->getPose();
    this->yProfile->setVelocity(this->getRPM());
    this->yProfile->setFinalVelocity(settle ? 0 : 100);

    // Timeout determined experimentally
    const uint32_t timeoutMs = (distance / 3.0) * 1E3;
    Timer timer;
    timer.start(timeoutMs);

    while (traveledDist < distance && !timer.isCompleted()) {
      if (!hasFreshPose()) { stop(); return; }
      const Pose currentPose = odometry->getPose();
      traveledDist += currentPose.distanceTo(previousPose);
      previousPose = currentPose;
      remainingDist = distance - traveledDist;
      if (remainingDist <= 0) break;
      now = pros::micros() / 1E6;
      dt = now - lastTime;
      midSpeed = this->yProfile->update(remainingDist, dt);
      lastTime = now;

      this->driveInArc(radius, sign * midSpeed);

      pros::delay(20);
    }

    if (settle) this->stop();
  }

  /// @brief Makes the robot drive in an arc motion to a specified point in the
  /// field
  /// @param x The x coordinate of the point we want to go to in \b meters
  /// @param y The y coordinate of the point we want to go to in \b meters
  /// @note Odometry must be working for global positioning on the field
  /// @see https://www.desmos.com/calculator/5abb373276
  void driveInArcTo(const double &x, const double &y) {
    if (!hasFreshPose()) { stop(); return; }
    // Get the current pose
    Vector position = odometry->getPosition();
    position.SetPosition(math::inchesToMeters(position.GetX()), math::inchesToMeters(position.GetY()));
    double heading = odometry->getDegrees();
    Vector target = Vector().SetPosition(x, y);

    // X is forward and Y is right, matching the pose heading convention.
    heading *=  M_PI / 180;

    // (heading - π/2) % π cannot be 0 because tan(heading) would not be defined
    const bool isTanHeadingDefined = std::fmod(heading - M_PI_2, M_PI) != 0;

    // Calculate slopes of tangent to circular path and secant that cuts through current point and desired point
    double m_t = isTanHeadingDefined ? std::tan(heading) : DBL_MAX;
    double m_s = (position.GetX() != x) ? (position.GetY() - y) / (position.GetX() - x) : DBL_MAX;

    // Avoid 0 division later by switching to a very small value if a 0 slope arises
    m_t = m_t == 0 ? DBL_MIN : m_t;
    m_s = m_s == 0 ? DBL_MIN : m_s;

    // Get midpoint of the secant
    Vector midpoint = Vector().SetPosition((position.GetX() + x) / 2, (position.GetY() + y) / 2);

    // Calculate the position of the center of the circular path
    double centerX = (midpoint.GetY() - position.GetY() - (position.GetX() / m_t) + (midpoint.GetX() / m_s)) / ((-1 / m_t) + (1 / m_s));
    double centerY = ((-1 / m_t) * (centerX - position.GetX())) + position.GetY();
    Vector center = Vector().SetPosition(centerX, centerY);

    // Get the radius using the pythagorean theorem
    double radius = std::hypot(position.GetX() - center.GetX(), position.GetY() - center.GetY());

    // Determine the angle with some geometry and trigonometry
    double angle = math::getAngleOfArc(position, target, center);

    // Use a projection to determine which way we are turning
    const double projectionStep = 0.001;
    const Vector projection = Vector().SetPosition(position.GetX() + (projectionStep * std::cos(heading)),
                                                  position.GetY() + (projectionStep * std::sin(heading)));
    const double projectionAngle = math::getAngleInCircle(projection, center);
    
    const double positionAngle = math::getAngleInCircle(position, center);
    const double targetAngle = math::getAngleInCircle(target, center);
    
    // If going clockwise, the center is to the right (positive radius) and to the left in a counter-clockwise movement (negative radius)
    const bool clockwise = (targetAngle < projectionAngle && projectionAngle < positionAngle) || (projectionAngle < positionAngle && positionAngle < targetAngle) || (positionAngle < targetAngle && targetAngle < projectionAngle);
    if (!clockwise) { radius *= -1; }
    
    // Check if we have to go the long way around
    const bool longWay = (math::getAngleOfArc(projection, target, center) > angle) || (positionAngle < targetAngle && targetAngle < projectionAngle);
    if (longWay) { angle = 360 - angle; }

    this->driveAngleOfArc(math::metersToInches(radius), angle);
  }

  /// @brief Turns the robot towards a specific direction
  /// @param x The x component of the point we wish to face
  /// @param y The y component of the point we wish to face
  /// @note Uses coordinate system from GPS in \b meters
  void turnToPoint(const double &x, const double &y) {
    if (!hasFreshPose()) { stop(); return; }
    Vector target = Vector().SetPosition(math::metersToInches(x),
                                          math::metersToInches(y));
    // Determine current position
    Pose current = odometry->getPose();
    // Do the movement
    turn(math::calculateTurn(target, current));
  }

  /// @brief Turns the robot to an absolute heading
  /// @param heading The target heading in \b degrees (same convention as odometry)
  /// @param settle If true, robot will stop after movement, if false, it will proceed at a constant speed
  void turnToHeading(const double &heading, bool settle = true) {
    turn(shortestAngleError(heading, odometry->getDegrees()), settle);
  }
  

  /// @brief Goes to the target point
  /// @param x The x component of the place where we want to go using the gps coordinate system (x, y) both need to be in the range (-1.8, 1.8)
  /// @param y The y component of the place where we want to go using the gps coordinate system (x, y) both need to be in the range (-1.8, 1.8)
  /// @note Uses coordinate system from GPS in \b meters
  void goToPoint(const double &x, const double &y) {
    if (!hasFreshPose()) { stop(); return; }
    Vector target = Vector().SetPosition(x, y);
    // Determine current position
    Vector current = odometry->getPosition();
    current.SetPosition(math::inchesToMeters(current.GetX()), math::inchesToMeters(current.GetY()));
    // Do the movement
    const Vector targetInches = Vector().SetPosition(math::metersToInches(x), math::metersToInches(y));
    turn(math::calculateTurn(targetInches, odometry->getPose()));
    move(math::findDistance(target, current));
  }


  public:
  /// Shared motion-profile goToPose for holonomic drives (X, H, Mecanum).
  /// Ends on POSITION only; heading is steered during the move but is the caller's job to verify.
   MovementStatus goToPoseProfiled(const Pose& target) {
    if (!isFinitePose(target)) { stop(); return MovementStatus::INVALID_TARGET; }
    if (isCancelled()) { stop(); return MovementStatus::CANCELLED; }
    if (!hasFreshPose()) { stop(); return MovementStatus::POSE_LOST; }

    const double delay = 20;  // ms
    // Copied verbatim from the old per-class code. NOTE: these differ from DRIVE_WIDTH/DRIVE_LENGTH in constants.hpp.
    const double drive_width = 10.5;
    const double drive_length = 8.25;
    const double ROBOT_RADIUS = hypot(drive_width, drive_length) / 2;
    const double circumference = M_TWOPI * ROBOT_RADIUS;

    const Pose start = odometry->getPose();
    const double dist0 = std::hypot(target.x - start.x, target.y - start.y);
    // Already within tolerance: nothing to move, so no deadline applies.
    if (dist0 <= GO_TO_POSE_ARRIVAL_TOLERANCE_INCHES) { stop(); return MovementStatus::SUCCESS; }

    // Timeout reuses the formulas already in driveProfiled()/turnProfiled().
    const double ang0 = std::fabs(shortestAngleError(target.theta, start.theta));
    Timer timer;
    timer.start(std::max(toTimeoutMs((dist0 / 3.0) * 1E3), toTimeoutMs(std::sqrt(ang0 / 2.0) * 1E3)));

    MovementStatus status = MovementStatus::STALLED;
    while (true) {
      if (isCancelled()) { status = MovementStatus::CANCELLED; break; }
      if (!hasFreshPose()) { status = MovementStatus::POSE_LOST; break; }
      const Pose current = odometry->getPose();                                // one snapshot per iteration
      if (timer.isCompleted()) { status = MovementStatus::TIMEOUT; break; }    // deadline beats arrival

      const double remX = target.x - current.x;
      const double remY = target.y - current.y;
      const double remTheta = shortestAngleError(target.theta, current.theta);
      pros::lcd::print(0, "(x, y, theta): (%.2f, %.2f, %.2f)", current.x, current.y, current.theta);

      if (std::hypot(remX, remY) <= GO_TO_POSE_ARRIVAL_TOLERANCE_INCHES) { status = MovementStatus::SUCCESS; break; }

      const double xSign = (remX > 0) - (remX < 0);
      const double ySign = (remY > 0) - (remY < 0);
      const double thetaSign = (remTheta > 0) - (remTheta < 0);

      double x = this->xProfile->update(std::fabs(remX)) * xSign;
      double y = this->yProfile->update(std::fabs(remY)) * ySign;
      double theta = this->thetaProfile->update(circumference * (std::fabs(remTheta) / 360.0)) * thetaSign;

      // Field-frame speeds -> robot frame. Odometry convention: heading 0 faces +x, +y is the robot's
      // right at heading 0, heading grows clockwise (Odometry::update: forward = (cos h, sin h)).
      const double h = current.theta * M_PI / 180.0;
      const double forward  =  x * std::cos(h) + y * std::sin(h);
      const double sideways = -x * std::sin(h) + y * std::cos(h);
      pros::lcd::print(3, "h %.0f fwd %.0f side %.0f", current.theta, forward, sideways);   // optional diagnostic
      this->holonomic(forward, sideways, theta);

      pros::delay(delay);
    }

    pros::lcd::clear();
    this->stop();
    return status;
  }
  

  /// @brief Goes to the target pose. Each drivetrain implements this.
  /// @return SUCCESS only if the robot arrived within tolerance; otherwise TIMEOUT, CANCELLED, STALLED or POSE_LOST.
  /// @note The final heading is NOT turned to: call `correctHeading(pose.theta, cfg, status)` afterwards.
  virtual MovementStatus goToPose(const Pose& pose) = 0;

  public:
  /// @brief Follows a path with pure pursuit. TRANSLATION ONLY.
  /// @return SUCCESS only if the robot arrived within tolerance of the last pose and the deadline had not passed;
  ///         otherwise TIMEOUT, CANCELLED, STALLED or POSE_LOST.
  /// @note Intermediate headings are ignored, and this does NOT turn to `path.back().theta` (the old version did, even
  ///       after a timeout). For final alignment use `followAndAlign()`, or `correctHeading(path.back().theta, cfg, status)`.
  virtual MovementStatus follow(const std::vector<Pose>& path) {
    if (path.empty()) { stop(); return MovementStatus::STALLED; }   // nothing to follow: never "success"
    for (const Pose& p : path) {
      if (!isFinitePose(p)) { stop(); return MovementStatus::INVALID_TARGET; }
    }
    if (isCancelled()) { stop(); return MovementStatus::CANCELLED; }
    if (!hasFreshPose()) { stop(); return MovementStatus::POSE_LOST; }

    const Pose goal = path.back();
    const Pose start = odometry->getPose();
    // Already within tolerance: nothing to follow, so no deadline applies.
    if (start.distanceTo(goal) <= FOLLOW_ARRIVAL_TOLERANCE_INCHES) { stop(); return MovementStatus::SUCCESS; }

    PurePursuit controller = PurePursuit(*this->yProfile, *this->thetaProfile, 5, FOLLOW_ARRIVAL_TOLERANCE_INCHES, 2.5);

    double dt = 0.02;
    double now = pros::micros() / 1E6;
    double lastTime = now;

    // Approach distance + path length (length() is ~0 for a one-point path, which is how goToPose reaches here).
    const uint32_t timeoutMs = toTimeoutMs((start.distanceTo(path.front()) + math::length(path)) * 1E3);
    Timer timer;
    timer.start(timeoutMs);

    MovementStatus status = MovementStatus::STALLED;
    while (true) {
      if (isCancelled()) { status = MovementStatus::CANCELLED; break; }
      if (!hasFreshPose()) { status = MovementStatus::POSE_LOST; break; }
      const Pose current = odometry->getPose();
      const double distance = current.distanceTo(goal);
      if (timer.isCompleted()) { status = MovementStatus::TIMEOUT; break; }   // deadline beats arrival
      if (distance <= FOLLOW_ARRIVAL_TOLERANCE_INCHES) { status = MovementStatus::SUCCESS; break; }

      now = pros::micros() / 1E6;
      dt = now - lastTime;
      lastTime = now;
      std::pair<double, double> output = controller.follow(path, current, dt);

      // Controller gave up while still outside tolerance (e.g. lookahead point inside its deadband).
      if (output.first == 0 && output.second == 0) { status = MovementStatus::STALLED; break; }

      this->tank(output.first, output.second);

      pros::lcd::print(0, "Current: Pose(%.2f, %.2f, %.2f)", current.x, current.y, current.theta);
      pros::lcd::print(1, "Target: Pose(%.2f, %.2f, %.2f)", goal.x, goal.y, goal.theta);
      pros::lcd::print(2, "Distance: %.2f", distance);
      pros::c::controller_print(pros::E_CONTROLLER_MASTER, 0, 0, "Distance: %.2f", distance);

      pros::delay(10);
    }

    this->stop();
    return status;
  }

  /// @brief Scales a joystick input to drivetrain motor intensity according to a percentage
  /// @param input The joystick input to be scaled
  /// @param percentage The percentage of the drivetrain's `MAX_RPM` to scale to
  /// @return The `input` scaled to the `MAX_RPM` of the drivetrain as per `percentage`
  static double applySpeed(const double& input, const double& percentage){
    return input * MAX_RPM * percentage;
  }
};

}  // namespace aon
