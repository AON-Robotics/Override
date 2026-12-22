#include "../../../include/aon/drivetrain/differential-drive.hpp"
#include <array>
#include <cstdio>
#include <new>
#include <type_traits>

namespace aon {

// The path worker owns request storage and motor writes across callback deletion.
// Callbacks transfer only bounded plain data and wait without application locks.
class Drivetrain::PersistentPathWorker final : public Drivetrain::PathWorker {
  using Status = PurePursuit::Status;
  static_assert(std::atomic<uint32_t>::is_always_lock_free &&
                std::atomic<PathOwner>::is_always_lock_free &&
                std::atomic<pros::task_t>::is_always_lock_free,
                "Callback mailboxes require lock-free epoch/task atomics");
  static_assert(std::is_trivially_copyable<Pose>::value,
                "Deletable submitters may transfer only trivial request data");
  enum Phase : uint32_t { FREE, WRITING, READY, EXECUTING, DONE };
  static constexpr uint32_t phaseMask = 7, callbackBit = 8, epochMask = 0x0fffffff;
  static constexpr size_t maximumPoints = 4096;
  Drivetrain& drive;
  std::atomic<bool> ready{false};
  std::atomic<uint32_t> callbackEpoch{0};
  std::atomic<pros::task_t> callbackTask{nullptr};
  pros::task_t executor = nullptr;
  std::atomic<uint32_t> stopRequested{0}, stopCompleted{0};
  std::atomic<bool> stopSucceeded{true};
  static constexpr uint32_t stopTimeoutMs = 250;

  bool stopFailed() {
    drive.pathOwner.store(PathOwner::FAULT);
    drive.pathStatus.store(Status::CONTROL_FAILURE);
    return false;
  }

  struct Request {
    std::atomic<uint32_t> token{FREE};
    // Only trivially destructible data is written by a deletable submitter.
    // An interrupted copy can be abandoned without repairing a vector/allocator.
    std::array<Pose,maximumPoints> points;
    std::array<double,maximumPoints> caps;
    size_t count = 0, capCount = 0, captureCapacity = 0;
    uint32_t timeoutMs = 0, submittedAt = 0, originRevision = 0;
    std::atomic<uint32_t> generation{0};
    bool reversed = false, hasTrace = false, invalidTrace = false;
    PathResult result;
    PathTrace capture;
    // These containers are accessed only by the persistent executor, or by a
    // live submitter after DONE. They are never modified during request transfer.
    std::unique_ptr<PathSample[]> samples;
    size_t allocated = 0;
  } request;

  static void wait() { pros::c::task_delay(1); }
  uint32_t epoch() const { return callbackEpoch.load() & epochMask; }
  uint32_t stamp() const {
    return (epoch()<<4) | (pros::c::task_get_current()==callbackTask.load() ? callbackBit : 0);
  }
  bool stale(uint32_t token) const { return (token>>4)!=epoch(); }
  void reclaim(std::atomic<uint32_t>& token) {
    uint32_t value = token.load();
    if ((value&callbackBit) && stale(value) && (value&phaseMask)!=EXECUTING)
      token.compare_exchange_strong(value,FREE);
  }
  void executeRequests() {
    while (true) {
      if (!ready.load()) { wait(); continue; }
      const uint32_t stop = stopRequested.load();
      if (stop != stopCompleted.load()) {
        std::lock_guard<pros::Mutex> lock(drive.pathCommandMutex);
        drive.pathCancelGeneration.fetch_add(1);
        const bool stopped = drive.stopPathMotors();
        stopSucceeded.store(stopped);
        if (!stopped) { drive.pathMotorFailure = true; stopFailed(); }
        stopCompleted.store(stop);
      }
      reclaim(request.token);
      uint32_t token=request.token.load();
      if ((token&phaseMask)!=READY ||
          !request.token.compare_exchange_strong(token,(token&~phaseMask)|EXECUTING)) {
        wait(); continue;
      }
      PathResult result;
      result.status=result.translationStatus=Status::CANCELLED;
      request.capture=PathTrace{};
      PathOwner owner = PathOwner::MANUAL;
      const bool acquired = !stale(token) &&
          drive.pathOwner.compare_exchange_strong(owner,PathOwner::PATH);
      bool executed = false;
      if (acquired && !stale(token) &&
          request.generation==drive.pathCancelGeneration.load()) {
        try {
          // Allocation and configuration copying belong to the durable owner.
          std::vector<Pose> path(request.points.begin(),request.points.begin()+request.count);
          std::vector<double> caps(request.caps.begin(),request.caps.begin()+request.capCount);
          if (request.hasTrace && !request.invalidTrace) {
            if (request.captureCapacity > request.allocated) {
              request.samples.reset();
              request.samples.reset(new(std::nothrow) PathSample[request.captureCapacity]);
              request.allocated = request.samples ? request.captureCapacity : 0;
            }
            request.capture.samples=request.samples.get();
            request.capture.capacity=std::min(request.captureCapacity,request.allocated);
          } else if (request.invalidTrace) request.capture.capacity=1;
          const uint32_t spent=uint32_t(pros::millis()-request.submittedAt);
          // Copy/queue time consumes translation's cooperative budget too.
          const uint32_t budget=spent>=request.timeoutMs ? 0 : request.timeoutMs-spent;
          // Recheck after preparation: a mode change must not lend a new epoch
          // to an old READY request. Mode handoff also waits for this scope.
          if (!stale(token) && request.generation==drive.pathCancelGeneration.load()) {
            executed = true;
            result=drive.executePath(path,budget,caps,request.reversed,
                request.hasTrace ? &request.capture : nullptr,request.generation,request.originRevision);
          }
        } catch (...) {
          executed = true;
          std::lock_guard<pros::Mutex> lock(drive.pathCommandMutex);
          if (!drive.stopPathMotors()) { drive.pathMotorFailure = true; stopFailed(); }
          result.status=result.translationStatus=Status::CONTROL_FAILURE;
          drive.pathStatus.store(Status::CONTROL_FAILURE);
        }
      }
      if (acquired && !executed) {
        owner = PathOwner::PATH;
        drive.pathOwner.compare_exchange_strong(owner,PathOwner::MANUAL);
      }
      if (drive.pathOwner.load()==PathOwner::FAULT)
        result.status=Status::CONTROL_FAILURE;
      result.elapsedMs=uint32_t(pros::millis()-request.submittedAt);
      request.capture.status=result.status;
      request.capture.translationStatus=result.translationStatus;
      drive.pathStatus.store(result.status);
      request.result=result;
      request.token.store((token&~phaseMask)|DONE);
    }
  }

 public:
  explicit PersistentPathWorker(Drivetrain& owner):drive(owner) {}
  bool start() {
    callbackTask.store(pros::c::task_get_current());
    executor=pros::c::task_create([](void* self) {
      static_cast<PersistentPathWorker*>(self)->executeRequests();
    },this,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,"AON path execution");
    ready.store(executor != nullptr);
    return ready.load();
  }
  bool ownsExecution() const override {
    return ready.load() && pros::c::task_get_current()==executor;
  }
  PathResult follow(const std::vector<Pose>& path,uint32_t timeoutMs,
      const std::vector<double>& caps,bool reversed,
      PathTrace* trace) override {
    PathResult rejected;
    rejected.status=Status::CONTROL_FAILURE;
    if (!ready.load() || drive.pathOwner.load()==PathOwner::FAULT) return rejected;
    const uint32_t identity=stamp();
    const uint32_t generation=drive.pathCancelGeneration.load();
    uint32_t free=FREE;
    if (!request.token.compare_exchange_strong(free,identity|WRITING)) return rejected;
    request.generation=generation;
    request.originRevision=drive.odometry ? drive.odometry->getOriginRevision() : 0;
    request.submittedAt=pros::millis(); request.timeoutMs=timeoutMs;
    // Oversize or mismatched inputs reach the original executor as invalid
    // geometry; bounded transfer never reads beyond the caller's containers.
    request.count=path.size()<=maximumPoints ? path.size() : 0;
    request.capCount=caps.size()<=maximumPoints ? caps.size() : 0;
    if ((!caps.empty() && caps.size()!=path.size()) || caps.size()>maximumPoints)
      request.count=0;
    for (size_t i=0;i<request.count;++i) request.points[i]=path[i];
    for (size_t i=0;i<request.capCount;++i) request.caps[i]=caps[i];
    request.reversed=reversed;
    request.hasTrace=trace!=nullptr;
    request.captureCapacity=trace ? std::min(trace->capacity,PathTrace::maxWorkerSamples) : 0;
    request.invalidTrace=trace && trace->capacity && !trace->samples;
    request.token.store(identity|READY);
    while (request.token.load()!=(identity|DONE)) wait();
    const PathResult result=request.result;
    if (trace) {
      const auto storage=trace->samples;
      const size_t capacity=trace->capacity;
      *trace=request.capture;
      trace->samples=storage; trace->capacity=capacity;
      for (size_t i=0;i<trace->size;++i) storage[i]=request.samples[i];
    }
    // Only the surviving caller may reset manual state after terminal zeros.
    if (drive.pathOwner.load()==PathOwner::PATH && !stale(identity)) {
      drive.resetPathSlew();
      PathOwner owner = PathOwner::PATH;
      drive.pathOwner.compare_exchange_strong(owner,PathOwner::MANUAL);
    }
    request.token.store(FREE);
    return result;
  }
  bool stopAndWait() override {
    // External revocation joins the path's terminal stop. Only mode entry
    // can take over from a deleted caller and release STOPPING to MANUAL.
    const uint32_t started = pros::millis();
    while (true) {
      const auto owner = drive.pathOwner.load();
      if (owner==PathOwner::MANUAL) return true;
      // A delayed waiter can miss MANUAL between two independent requests.
      if (owner==PathOwner::PATH && request.generation.load()==drive.pathCancelGeneration.load())
        return true;
      if (owner==PathOwner::FAULT || uint32_t(pros::millis()-started)>=stopTimeoutMs)
        return stopFailed();
      wait();
    }
  }
  bool stopForMode() {
    if (!ready.load()) return stopFailed();
    const uint32_t started = pros::millis();
    const uint32_t ticket = stopRequested.fetch_add(1) + 1;
    // Outstanding stops must span fewer than 2^31 tickets across rollover.
    while (int32_t(stopCompleted.load() - ticket) < 0) {
      if (uint32_t(pros::millis()-started)>=stopTimeoutMs) return stopFailed();
      wait();
    }
    if (!stopSucceeded.load() || uint32_t(pros::millis()-started)>=stopTimeoutMs ||
        drive.pathOwner.load()==PathOwner::FAULT)
      return stopFailed();
    drive.resetPathSlew();
    PathOwner stopping = PathOwner::STOPPING;
    return drive.pathOwner.compare_exchange_strong(stopping,PathOwner::MANUAL) || stopFailed();
  }
  bool beginMode() override {
    // Only framework callback entry proves its predecessor can no longer write.
    const auto owner = drive.pathOwner.exchange(PathOwner::STOPPING);
    callbackTask.store(pros::c::task_get_current());
    callbackEpoch.fetch_add(1);
    drive.pathEnabled.store(false);
    drive.pathCancelGeneration.fetch_add(1);
    reclaim(request.token);
    if (owner==PathOwner::FAULT) return stopFailed();
    if (owner==PathOwner::MANUAL) {
      PathOwner stopping = PathOwner::STOPPING;
      return drive.pathOwner.compare_exchange_strong(stopping,PathOwner::MANUAL) || stopFailed();
    }
    return stopForMode();
  }
};

bool Drivetrain::initializePathWorker() {
  if (pathWorkerRequired) return pathWorkerStarted;
  pathWorkerRequired=true;
  auto* worker=new(std::nothrow) PersistentPathWorker(*this);
  if (!worker) { pathOwner.store(PathOwner::FAULT); pathEnabled.store(false); pathStatus.store(PurePursuit::Status::CONTROL_FAILURE); return false; }
  pathWorker.reset(worker);
  const bool started=worker->start();
  pathWorkerStarted=started;
  if (!started) { pathOwner.store(PathOwner::FAULT); pathEnabled.store(false); pathStatus.store(PurePursuit::Status::CONTROL_FAILURE); }
  return started;
}

bool Drivetrain::stopPath() {
  const bool stopped = pathWorker ? pathWorker->beginMode() : pathOwner.load()!=PathOwner::FAULT;
  if (!stopped) std::printf("Path stop failed or timed out; drive disabled\n");
  return stopped;
}

PurePursuit::Status Drivetrain::publishPath(uint32_t generation, uint32_t originRevision,
                                          double left, double right) {
  std::lock_guard<pros::Mutex> lock(pathCommandMutex);
  if (pathOwner.load()==PathOwner::FAULT) return PurePursuit::Status::CONTROL_FAILURE;
  if (!pathEnabled.load() || pathCancelGeneration.load() != generation)
    return PurePursuit::Status::CANCELLED;
  auto frame = odometry->tryLockOrigin();
  if (!frame || odometry->getOriginRevision() != originRevision)
    return PurePursuit::Status::CONTROL_FAILURE;
  if (pathMotorFailure || !commandPath(left,right)) {
    pathMotorFailure = true;
    return PurePursuit::Status::CONTROL_FAILURE;
  }
  return PurePursuit::Status::RUNNING;
}

void Drivetrain::stop() {
  pathCancelGeneration.fetch_add(1);
  if (pathWorkerStarted && !pathWorker->ownsExecution()) {
    if (pathOwner.load()!=PathOwner::MANUAL) { pathWorker->stopAndWait(); return; }
    // Ordinary stops stay on the caller; it must not retain a worker-owned lock.
    if (stopPathMotors()) resetPathSlew();
    else { pathOwner.store(PathOwner::FAULT); pathStatus.store(PurePursuit::Status::CONTROL_FAILURE); }
    return;
  }
  std::lock_guard<pros::Mutex> lock(pathCommandMutex);
  if (!stopPathMotors()) { pathMotorFailure = true; pathOwner.store(PathOwner::FAULT); }
  else if (!pathWorkerStarted) resetPathSlew();
}

void Drivetrain::cancelPath() {
  pathCancelGeneration.fetch_add(1);
  if (pathWorkerStarted && !pathWorker->ownsExecution()) {
    if (pathOwner.load()!=PathOwner::MANUAL) pathWorker->stopAndWait();
    return;
  }
  std::lock_guard<pros::Mutex> lock(pathCommandMutex);
}

void Drivetrain::setPathEnabled(bool enabled) {
  if (!enabled) {
    pathEnabled.store(false);
    pathCancelGeneration.fetch_add(1);
  }
  if (pathWorkerStarted && !pathWorker->ownsExecution()) {
    if (!enabled && pathOwner.load()!=PathOwner::MANUAL) pathWorker->stopAndWait();
    pathEnabled.store(enabled && pathOwner.load()!=PathOwner::FAULT);
    return;
  }
  std::lock_guard<pros::Mutex> lock(pathCommandMutex);
  if (!enabled) pathCancelGeneration.fetch_add(1);
  pathEnabled.store(enabled && pathOwner.load()!=PathOwner::FAULT);
  if (!enabled && !stopPathMotors()) { pathMotorFailure = true; pathOwner.store(PathOwner::FAULT); }
}

Drivetrain::PathResult Drivetrain::followPath(const std::vector<Pose>& path, uint32_t timeoutMs,
    const std::vector<double>& caps, bool reversed,
    PathTrace* trace) {
  if (pathWorker && !pathWorker->ownsExecution())
    return pathWorker->follow(path, timeoutMs, caps, reversed, trace);
  const auto result = executePath(path, timeoutMs, caps, reversed, trace,
                                  pathCancelGeneration.load(), odometry ? odometry->getOriginRevision() : 0);
  if (pathOwner.load()!=PathOwner::FAULT) resetPathSlew();
  return result;
}

void Drivetrain::follow(const std::vector<Pose>& path) { (void)followPath(path); }

bool DifferentialDrive::commandPath(double left, double right) {
  // Pure Pursuit has already profiled and bounded these commands. A second,
  // independent wheel slew limiter can override speed caps and curvature.
  // Conversion must preserve coupled center/turn bounds, not just each wheel.
  const auto command = PurePursuit::motorCommands(left,right,thetaProfile->getMaxVelocity());
  const auto l = leftMotors.moveVelocityDirect(command.first);
  const auto r = rightMotors.moveVelocityDirect(command.second);
  return l == 1 && r == 1;
}

bool DifferentialDrive::stopPathMotors() {
  // Always attempt both zeros, even when one transport reports failure.
  const auto l = leftMotors.moveVelocityDirect(0);
  const auto r = rightMotors.moveVelocityDirect(0);
  return l == 1 && r == 1;
}


void DifferentialDrive::resetPathSlew() {
  leftMotors.resetSlew();
  rightMotors.resetSlew();
}

void DifferentialDrive::tank(const double &left, const double &right){
  if (pathOwner.load()!=PathOwner::MANUAL) return;
  this->leftMotors.move_velocity(left);
  this->rightMotors.move_velocity(right);
}

void DifferentialDrive::setBrakeMode(pros::MotorBrake brakeMode){
  leftMotors.set_brake_mode_all(brakeMode);
  rightMotors.set_brake_mode_all(brakeMode);
}

void DifferentialDrive::setGearset(pros::MotorGears gearset){
  leftMotors.set_gearing_all(gearset);
  rightMotors.set_gearing_all(gearset);
}

void DifferentialDrive::setEncoderUnits(pros::MotorEncoderUnits units){
  const auto resetEncoders = [this, units] {
    for (auto* motors : {&leftMotors, &rightMotors}) {
      motors->set_encoder_units_all(units);
      motors->tare_position_all();
    }
  };
  if (odometry) odometry->resetMotorBaselines(resetEncoders);
  else resetEncoders();
}

void DifferentialDrive::setSlewRate(double slew){
  leftMotors.SetAcceleration(slew);
  rightMotors.SetAcceleration(slew);
}

double DifferentialDrive::getRPM(){
  // Give both sides equal weight even when their motor counts differ.
  const auto mean = [](const SmartMotorGroup& group) {
    const int count = group.size();
    if (count <= 0) return double(PROS_ERR_F);
    double sum = 0;
    for (int i = 0; i < count; ++i) sum += group.get_actual_velocity(i);
    return sum / count;
  };
  return (mean(leftMotors) + mean(rightMotors)) / 2;
}

void DifferentialDrive::goToPose(const Pose& pose) {
  if (!odometry->hasFreshPose()) { stop(); return; }
  PurePursuit controller = PurePursuit(*this->yProfile, *this->thetaProfile, 5, 2.5, 2.5);

  std::pair<double, double> output = {-1, -1};

  double dt = 0.02;
  double now = pros::micros() / 1E6;
  double lastTime = now;

  // Generous timeout
  const uint32_t timeoutMs = (this->odometry->getPose().distanceTo(pose)) * 1E3;
  Timer timer;
  timer.start(timeoutMs);
  while (odometry->getPose().distanceTo(pose) > 2.0 && !timer.isCompleted()){
    if (!odometry->hasFreshPose()) { stop(); return; }
    now = pros::micros() / 1E6;
    dt = now - lastTime;
    output = controller.go(pose, this->odometry->getPose(), dt);
    lastTime = now;
    this->tank(output.first, output.second);

    pros::lcd::print(0, "Current: Pose(%.2f, %.2f, %.2f)", odometry->getX(), odometry->getY(), odometry->getDegrees());
    pros::lcd::print(1, "Target: Pose(%.2f, %.2f, %.2f)", pose.x, pose.y, pose.theta);
    pros::lcd::print(2, "Distance: %.2f", odometry->getPose().distanceTo(pose));
    pros::c::controller_print(pros::E_CONTROLLER_MASTER, 0, 0, "Distance: %.2f", odometry->getPose().distanceTo(pose));

    if (output.first == 0 && output.second == 0) { break; }

    pros::delay(10);
  }

  if (odometry->hasFreshPose()) this->turnToHeading(pose.theta);

  this->stop();
}

Drivetrain::PathResult Drivetrain::executePath(const std::vector<Pose>& path, uint32_t timeoutMs,
    const std::vector<double>& caps, bool reversed,
    PathTrace* trace, uint32_t generation, uint32_t originRevision) {
  using Status = PurePursuit::Status;
  PathResult result;
  if (pathOwner.load()==PathOwner::FAULT || (pathWorkerRequired && !pathWorker)) {
    result.status = Status::CONTROL_FAILURE;
    return result;
  }
  if (pathActive.exchange(true)) {
    result.status = Status::CONTROL_FAILURE;
    return result;
  }
  // Reentrant requests fail above without waiting for the command mutex.
  struct ReleaseOnExit {
    Drivetrain* drive;
    ~ReleaseOnExit() { drive->pathActive.store(false); }
  } releaseOnExit{this};
  if (trace) trace->reset(); // rejected overlapping requests never touch capture
  bool admitted = false;
  {
    std::lock_guard<pros::Mutex> lock(pathCommandMutex);
    admitted = pathEnabled.load();
    if (admitted && pathCancelGeneration.load() == generation) pathMotorFailure = false;
    pathStatus.store(Status::RUNNING);
  }
  const uint32_t started = pros::millis();
  const auto requestStatus = [&] {
    if (pathCancelGeneration.load() != generation) return Status::CANCELLED;
    // A new coordinate frame can look like travel, even with a fresh timestamp.
    if (odometry && odometry->getOriginRevision() != originRevision) return Status::CONTROL_FAILURE;
    if (uint32_t(pros::millis()-started) >= timeoutMs)
      return Status::TIMEOUT;
    return Status::RUNNING;
  };
  auto finish = [&](Status status) {
    std::lock_guard<pros::Mutex> lock(pathCommandMutex);
    if (pathCancelGeneration.load() != generation && status != Status::CONTROL_FAILURE)
      status = Status::CANCELLED;
    // Publish terminal status only after both zero attempts have completed.
    // A failed terminal write must not be reported as settled success.
    const bool stopped = stopPathMotors();
    if (!stopped) { pathMotorFailure = true; pathOwner.store(PathOwner::FAULT); }
    if (pathCancelGeneration.load() != generation && status != Status::CONTROL_FAILURE)
      status = Status::CANCELLED;
    if (pathMotorFailure || pathOwner.load()==PathOwner::FAULT) status = Status::CONTROL_FAILURE;
    const uint32_t finished = pros::millis();
    if (status == Status::SUCCESS && odometry->getOriginRevision() != originRevision)
      status = Status::CONTROL_FAILURE;
    // Cooperative I/O may overrun a budget. Once writes return, a known
    // expired deadline must not become SUCCESS; stop errors/cancellation win.
    if (status == Status::SUCCESS &&
        uint32_t(finished-started) >= timeoutMs)
      status = Status::TIMEOUT;
    result.status = status;
    if (result.translationStatus == Status::IDLE) result.translationStatus = status;
    result.elapsedMs = uint32_t(finished-started);
    pathStatus.store(status);
    if (trace) {
      trace->status = status;
      trace->translationStatus = result.translationStatus;
      trace->terminalStopSucceeded = stopped;
    }
    return result;
  };
  if (!admitted) return finish(Status::CANCELLED);
  if (trace && trace->capacity && !trace->samples) return finish(Status::CONTROL_FAILURE);
  if (!supportsPurePursuit() || reversed)
    return finish(Status::UNSUPPORTED_CONFIGURATION);
  if (!yProfile || !thetaProfile) return finish(Status::CONTROL_FAILURE);
  constexpr double arrivalTolerance = 2.5; // inches
  PurePursuit controller(*yProfile, *thetaProfile, 5, arrivalTolerance, 2.5);
  const Status prepared = controller.setPath(path,caps);
  if (prepared != Status::RUNNING) return finish(prepared);
  result.finalHeading = controller.finalHeading();
  const auto record = [&](PathStage stage, const Pose& pose, uint32_t timestamp,
                          uint32_t interval, uint32_t compute, uint32_t publication,
                          double left, double right, Status status, bool published) {
    if (!trace) return;
    PathSample sample;
    sample.timestampUs = timestamp; sample.intervalUs = interval;
    sample.computeUs = compute; sample.publicationUs = publication;
    sample.stage = stage; sample.pose = pose; sample.diagnostics = result.diagnostics;
    sample.requestedLeftRPM = left; sample.requestedRightRPM = right;
    const auto pair = PurePursuit::motorCommands(left,right,thetaProfile->getMaxVelocity());
    sample.leftRPM = pair.first; sample.rightRPM = pair.second;
    sample.status = status; sample.published = published;
    trace->record(sample);
  };
  const auto publishAndRecord = [&](PathStage stage, const Pose& pose, uint32_t now,
                                   uint32_t elapsedUs, uint32_t computeUs,
                                   double left, double right) {
    const uint32_t publicationStart = trace ? uint32_t(pros::micros()) : 0;
    const Status status = publishPath(generation,originRevision,left,right);
    record(stage,pose,now,elapsedUs,computeUs,
           trace ? uint32_t(uint32_t(pros::micros())-publicationStart) : 0,
           left,right,status,status == Status::RUNNING);
    return status;
  };
  constexpr uint32_t lockTimeoutMs = 5; // half a nominal control period
  constexpr uint32_t maxAgeMs = uint32_t(PurePursuit::maxPathInterval * 1000);
#if GYRO_ENABLED
  // Encoder freshness alone can admit movement during IMU calibration.
  // Stop once while waiting, before starting the controller's sample clock.
  bool fusing;
  if (!odometry || !odometry->tryGetImuFusing(fusing,lockTimeoutMs))
    return finish(Status::CONTROL_FAILURE);
  if (!fusing) {
    if (const Status status = requestStatus(); status != Status::RUNNING) return finish(status);
    const Status stopped = publishPath(generation,originRevision,0,0);
    if (stopped != Status::RUNNING) return finish(stopped);
    do {
      pros::delay(10);
      if (const Status status = requestStatus(); status != Status::RUNNING) return finish(status);
      if (uint32_t(pros::millis()-started) >= 1000) return finish(Status::CONTROL_FAILURE);
      if (!odometry->tryGetImuFusing(fusing,lockTimeoutMs)) return finish(Status::CONTROL_FAILURE);
    } while (!fusing);
  }
#endif
  uint32_t lastTime = uint32_t(pros::micros());
  bool first = true;
  const auto sampleInterval = [&](uint32_t now) {
    const uint32_t elapsedUs = first ? 0 : uint32_t(now-lastTime);
    const double dt = first ? 0.01 : elapsedUs/1e6;
    first = false; lastTime = now;
    if (trace) trace->maxIntervalUs = std::max(trace->maxIntervalUs,elapsedUs);
    return std::make_pair(elapsedUs,dt);
  };
  while (true) {
    if (const Status status = requestStatus(); status != Status::RUNNING) return finish(status);
    Pose current;
    uint32_t estimateMs;
    if (!odometry || !odometry->getFreshPose(current, estimateMs, lockTimeoutMs) ||
        uint32_t(pros::millis()-estimateMs) > maxAgeMs)
      return finish(Status::CONTROL_FAILURE);
    const uint32_t now = uint32_t(pros::micros());
    const auto [elapsedUs,dt] = sampleInterval(now);
    const uint32_t computeStart = uint32_t(pros::micros());
    const auto output = controller.update(current, dt, estimateMs);
    const uint32_t computeUs = uint32_t(uint32_t(pros::micros())-computeStart);
    result.maxUpdateUs = std::max(result.maxUpdateUs,computeUs);
    result.diagnostics = controller.getDiagnostics();
    // Recheck asynchronous cancellation and deadline before publishing commands
    // or success. Zero commands alone are never evidence of completion.
    if (const Status status = requestStatus(); status != Status::RUNNING) return finish(status);
    if (const Status status = controller.status(); status != Status::RUNNING) {
      record(PathStage::TRANSLATION,current,now,elapsedUs,computeUs,0,
             output.first,output.second,status,false);
      result.translationStatus = status;
      return finish(status);
    }
    const Status published = publishAndRecord(PathStage::TRANSLATION,current,now,
        elapsedUs,computeUs,output.first,output.second);
    if (published != Status::RUNNING) return finish(published);
    pros::delay(10);
  }
}

}  // namespace aon
