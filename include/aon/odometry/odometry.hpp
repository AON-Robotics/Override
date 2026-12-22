#pragma once

#ifndef AON_SENSING_ODOMETRY_HPP_
#define AON_SENSING_ODOMETRY_HPP_

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <mutex>
#include <optional>
#include <vector>
#include "../constants.hpp"
#include "../../api.h"
#if GYRO_ENABLED
#include "../../api.h"
#endif
#include "../tools/vector.hpp"
#include "../math/pose.hpp"
#include "heading-fusion.hpp"


namespace aon {

    /**
     * \struct  ENCODER 
     *
     * \brief Store encoder data from current and previous odometry
     * iterations.
     * */
    struct ENCODER {
        double currentValue;
        double prevValue;
        double delta;
        double currentDistance;
        double previousDistance;
        double deltaDistance;

    };
    /**
     * \struct GYRO
     *
     * \brief Store gyro data from current and previous odometry
     * iterations.
     * */
    struct GYRO {
        double currentDegrees;
        double prevDegrees;
        double currentRadians;
        double deltaRadians;
        double deltaDegrees;

    };

    class Odometry {
    public:
        enum class HolonomicLayout { XDrive, Mecanum };

    private:
        // Reversal flags for encoders
        bool leftReversed;
        bool rightReversed;
        bool backReversed;

        pros::Mutex pose_mutex;
        Pose currentPose;
        Pose rawPose;
        Pose rawOrigin;
        Pose fieldOrigin;
        HeadingFusion headingFusion;
        bool imuFusing = false;
        std::uint32_t lastPacketMs = 0;
        std::uint32_t lastEstimateMs = 0;
        std::atomic<std::uint32_t> originRevision{0};
        pros::Mutex originMutex;
        bool hasPacket = false;
        bool hasRawPose = false;
        bool originPending = true;
        bool sparkConsumed = false;
        bool hasTrackingSample = false;
        bool hadBackSample = false;
        bool hasMotorSample = false;
        bool wasSparkFresh = false;
        double previousLeft = 0;
        double previousRight = 0;
        double previousBack = 0;
        double previousMotorLeft = 0;
        double previousMotorRight = 0;
        double sparkOffsetX = 0;
        double sparkOffsetY = 0;
        double previousSparkHeading = 0;
        double fallbackHeading = 0;
        struct PendingOtosFallback {
            Pose pose;
            HeadingFusion headingFusion;
            double wheelHeading;
            bool hadGap = false;
        };
        std::optional<PendingOtosFallback> pendingOtosFallback;
        std::uint32_t lastHolonomicSampleMs = 0;
        // Left/right for differential, FL/FR/BL/BR for holonomic.
        std::array<pros::MotorGroup*, 4> driveMotors{};
        std::optional<HolonomicLayout> holonomicLayout;
        std::array<std::vector<double>, 4> previousMotorRotations;
        int poseSource = 0;

        void resetEstimate(const Pose& pose);
        void invalidateOtos();
        void acceptPose(const Pose& raw, const std::optional<Pose>& newOrigin);
        bool holonomicMotorDelta(double& forward, double& right, double& heading);

    public: 
        Odometry(short left, short right, short back, short gps, short gyro);
        Odometry(const Odometry& other);

        double getX();
        double getY();

        Vector getPosition();
        void SetPosition(double x, double y);

        double getDegrees();
        void setDegrees(double degrees);

        double getRadians();
        void setRadians(double radians);

        // MAIN functions
        void resetInitial();
        void initialize();
        void update();
        void resetCurrent(double x, double y, double theta);
        Vector gpsPosition();
        Pose getPose();
        /// Copies a fresh pose and its estimate timestamp (milliseconds) together.
        bool getFreshPose(Pose& pose, std::uint32_t& estimateMs,
                          std::uint32_t timeoutMs = TIMEOUT_MAX);
        /// Changes on a field-frame reset, including an acknowledged Pi pose command.
        std::uint32_t getOriginRevision() const { return originRevision.load(); }
        /// Pin the coordinate frame through one motor write. Never wait on a reset.
        std::unique_lock<pros::Mutex> tryLockOrigin() {
            return std::unique_lock<pros::Mutex>(originMutex, std::try_to_lock);
        }
        /// True while any position source is updating.
        bool hasFreshPose();
        bool hasFreshOtos();
        /// 0 none, 1 motor encoders, 2 tracking wheels, 3 OTOS, 4 both.
        int getPoseSource();
        void setDriveMotorGroups(pros::MotorGroup* left, pros::MotorGroup* right);
        void setDriveMotorGroups(HolonomicLayout layout, pros::MotorGroup* frontLeft,
                                 pros::MotorGroup* frontRight, pros::MotorGroup* backLeft,
                                 pros::MotorGroup* backRight);
        /// Serialize encoder reconfiguration and taring with motor sampling.
        void resetMotorBaselines(const std::function<void()>& resetEncoders = {});
        bool isImuFusing();
        /// False means the lock timed out. On success, active reports fusion readiness.
        bool tryGetImuFusing(bool& active, std::uint32_t timeoutMs);
        double getOtosDegrees();


        //Debugging/Testing
        void debug();

        pros::Rotation encoderRight;
        pros::Rotation encoderLeft;//was in private 
        pros::Rotation encoderBack;
        pros::Gps gps;

        #if GYRO_ENABLED
        pros::Imu gyroscope;
        #endif

    

    };
}
#endif
