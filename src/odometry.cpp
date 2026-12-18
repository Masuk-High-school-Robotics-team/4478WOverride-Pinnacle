#include "motion/odometry.hpp"
#include "devices.hpp"
#include "lemlib/chassis/odom.hpp"
#include "motion/config.hpp"
#include <cerrno>
#include <cmath>
#include <cstdio>

namespace motion::odometry {
    namespace {

        // Protect the cached sample and LemLib globals from simultaneous reads and updates.
        pros::Mutex mutex;
        Sample latest;
        bool attempted = false;
        bool initialized = false;
        std::uint32_t sampledAt = 0;

        struct SensorFault {
            const char *reason = nullptr;
            int port = 0;
            int error = 0;
        };
        SensorFault latchedFault{"position tracking has not initialized"};

        // Construct these after the hardware globals, inside initialize().
        lemlib::TrackingWheel *leftWheel = nullptr;
        lemlib::TrackingWheel *rightWheel = nullptr;

        lemlib::Pose fieldPose() {
            auto pose = lemlib::getPose();
            // Both field axes follow the same forward direction as driveDistance().
            pose.x *= config::distanceMeasurementSign;
            pose.y *= config::distanceMeasurementSign;
            return pose;
        }

        // The current drivetrain has two blue-cartridge motors per side.
        SensorFault motorFault(pros::MotorGroup &group) {
            const auto values = group.get_position_all();
            const auto gears = group.get_gearing_all();
            if (values.size() != 2 || gears.size() != 2)
                return {"expected two motor readings for drive group starting at port",
                        std::abs(group.get_port())};
            for (std::uint8_t i = 0; i < values.size(); ++i) {
                if (!std::isfinite(values[i]))
                    return {"invalid drive motor encoder reading", std::abs(group.get_port(i))};
                if (gears[i] != pros::MotorGearset::blue)
                    return {"drive motor gearing unreadable or different from blue",
                            std::abs(group.get_port(i))};
            }
            return {};
        }

        // Position tracking needs a calibrated IMU and valid encoders on both drive sides.
        SensorFault sensorFault() {
            if (!imu.is_installed())
                return {"IMU not detected", imu.get_port()};
            if (imu.is_calibrating())
                return {"IMU reports calibration in progress", imu.get_port()};
            if (!std::isfinite(imu.get_rotation()))
                return {"invalid IMU rotation reading", imu.get_port(), errno};
            const auto leftFault = motorFault(left_mg);
            return leftFault.reason ? leftFault : motorFault(right_mg);
        }

        bool failInitialization(SensorFault fault) {
            mutex.take();
            latchedFault = fault;
            mutex.give();
            return false;
        }

        // Called only with mutex held: advance odometry and cache one consistent snapshot.
        void updateLocked() {
            // Latch faults: feeding invalid readings into LemLib would poison its baselines.
            // A sensor fault requires restarting the robot program after reconnecting hardware.
            if (!latest.healthy)
                return;
            latchedFault = sensorFault();
            if (latchedFault.reason) {
                latest.healthy = false;
                return;
            }
            lemlib::update();
            latest.pose = fieldPose();
            latest.leftDistance = leftWheel->getDistanceTraveled();
            latest.rightDistance = rightWheel->getDistanceTraveled();
            latest.distance = (latest.leftDistance + latest.rightDistance) / 2.0;
            latest.healthy = std::isfinite(latest.pose.x) && std::isfinite(latest.pose.y) &&
                             std::isfinite(latest.pose.theta) && std::isfinite(latest.distance);
            if (!latest.healthy)
                latchedFault = {"invalid position estimate or drive distance"};
            sampledAt = pros::millis();
        }
    } // namespace

    // Calibrate once at startup; the robot must stay stationary during calibration.
    bool initialize() {
        if (attempted)
            return initialized;
        attempted = true;
        if (!imu.is_installed())
            return failInitialization({"IMU not detected at startup", imu.get_port()});
        if (imu.reset() == PROS_ERR)
            return failInitialization({"IMU calibration could not start", imu.get_port(), errno});
        const auto start = pros::millis();
        do {
            pros::delay(10);
            if (pros::millis() - start >= 5000)
                return failInitialization({"IMU calibration timed out", imu.get_port()});
        } while (imu.is_calibrating());
        const auto fault = sensorFault();
        if (fault.reason)
            return failInitialization(fault);
        if (imu.set_rotation(0) == PROS_ERR)
            return failInitialization({"IMU rotation reset failed", imu.get_port(), errno});

        // These are motor-encoder adapters, not physical tracking wheels. Offsets are from center.
        // A clockwise turn decreases the left encoder distance and increases the right.
        // LemLib adds offset times heading change, so the left offset must be positive.
        leftWheel = new lemlib::TrackingWheel(&left_mg, config::wheelDiameter,
                                              config::trackWidth / 2, config::wheelRpm);
        rightWheel = new lemlib::TrackingWheel(&right_mg, config::wheelDiameter,
                                               -config::trackWidth / 2, config::wheelRpm);

        // Establish startup baselines once; movement commands never tare these encoders.
        leftWheel->reset();
        rightWheel->reset();
        lemlib::setSensors(lemlib::OdomSensors(leftWheel, rightWheel, nullptr, nullptr, &imu),
                           lemlib::Drivetrain(&left_mg, &right_mg, config::trackWidth,
                                              config::wheelDiameter, config::wheelRpm, 2));
        lemlib::setPose({0, 0, 0});
        latest.healthy = initialized = true;
        sampledAt = pros::millis();
        // Own the task instead of calling lemlib::init(): serialize update/get/setPose
        // because the library's global odometry functions do not provide a mutex.
        static pros::Task tracking([] {
            auto wake = pros::millis();
            while (true) {
                mutex.take();
                updateLocked();
                mutex.give();
                pros::Task::delay_until(&wake, config::loopMs);
            }
        });
        return true;
    }

    // Return a locked copy; samples older than 100 ms cannot safely guide a movement.
    Sample sample() {
        mutex.take();
        Sample value = latest;
        value.healthy = value.healthy && pros::millis() - sampledAt <= 100;
        mutex.give();
        return value;
    }

    // Change field coordinates without resetting the physical encoder or IMU readings.
    bool setPose(double x, double y, double heading) {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading))
            return false;
        if (!std::isfinite(static_cast<float>(x)) || !std::isfinite(static_cast<float>(y)) ||
            !std::isfinite(static_cast<float>(heading)))
            return false;
        mutex.take();
        updateLocked(); // consume pending sensor deltas before changing the field origin
        const bool healthy = latest.healthy;
        if (healthy) {
            lemlib::setPose(
                {static_cast<float>(config::distanceMeasurementSign * x),
                 static_cast<float>(config::distanceMeasurementSign * y),
                 static_cast<float>(heading)});
            latest.pose = fieldPose();
        }
        const auto fault = latchedFault;
        mutex.give();
        if (!healthy && fault.reason)
            std::printf("odometry,fault,%s,port=%d,errno=%d\n",
                        fault.reason, fault.port, fault.error);
        return healthy;
    }
} // namespace motion::odometry
