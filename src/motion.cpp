#include "motion/motion.hpp"
#include "devices.hpp"
#include "lemlib/driveCurve.hpp"
#include "motion/odometry.hpp"
#include <atomic>
#include <cstdio>

namespace motion {
    namespace {

        //shared motor access: only the current autonomous command or driver may write outputs
        pros::Mutex outputMutex;
        std::atomic<bool> autonomousEnabled{false};
        std::atomic<bool> driverEnabled{false};
        std::atomic<std::uint32_t> owner{0}, nextOwner{1};
        std::atomic<const char *> currentStatus{"Not initialized"};
        std::atomic<bool> initializationFinished{false};
        bool (*routeCancelRequested)() = nullptr; // Protected by outputMutex.

        //stop both sides caller needs to hold outputmutex
        void brakeLocked() {
            left_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
            right_mg.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
            left_mg.brake();
            right_mg.brake();
        }

        //reject non-finite gains and invalid settling/filter settings before moving
        bool validProfile(const PIDProfile &p) {
            return std::isfinite(p.kP) && p.kP >= 0 && std::isfinite(p.kI) && p.kI >= 0 &&
                   std::isfinite(p.kD) && p.kD >= 0 && std::isfinite(p.integralRange) &&
                   p.integralRange >= 0 && std::isfinite(p.integralLimit) && p.integralLimit >= 0 &&
                   std::isfinite(p.derivativeFilter) && p.derivativeFilter >= 0 &&
                   std::isfinite(p.tolerance) && p.tolerance >= 0 && p.settleMs < 0x80000000u &&
                   std::isfinite(p.largeTolerance) && p.largeTolerance >= 0 &&
                   p.largeSettleMs < 0x80000000u && std::isfinite(p.slew) && p.slew >= 0 &&
                   (p.tolerance > 0 || p.largeTolerance > 0);
        }

        // Validate the deadline, output overrides, and PID profiles before moving.
        bool validOptions(const Options &o) {
            const bool validVoltage = !o.maxVoltage ||
                (std::isfinite(*o.maxVoltage) && *o.maxVoltage > 0 &&
                 *o.maxVoltage <= config::motorMaxVoltage);
            const bool validAcceleration = !o.acceleration ||
                (std::isfinite(*o.acceleration) && *o.acceleration > 0);
            return o.timeoutMs > 0 && o.timeoutMs < 0x80000000u && validVoltage &&
                   validAcceleration && std::isfinite(o.pointTolerance) && o.pointTolerance > 0 &&
                   validProfile(o.distance) && validProfile(o.headingHold) && validProfile(o.turn);
        }

        //generation ownership still works if pros kills/restarts the autonomous task
        //lifecycle callbacks revoke it; no mutex held during a blocking movement
        struct Command {
            const Options options;
            std::uint32_t token = 0, start;
            Result admission = Result::settled;
            bool (*cancelRequested)() = nullptr;

            bool cancelled() const {
                return !autonomousEnabled || pros::competition::is_disabled() ||
                       (cancelRequested && cancelRequested());
            }

            //grab a unique command id and reject overlapping commands without messing with them
            explicit Command(const Options &value) : options(value), start(pros::millis()) {
                outputMutex.take();
                cancelRequested = routeCancelRequested;
                if (owner != 0 || cancelled())
                    admission = Result::cancelled;
                else {
                    token = nextOwner.fetch_add(1);
                    if (token == 0)
                        token = nextOwner.fetch_add(1);
                    owner = token;
                    if (!validOptions(options))
                        admission = Result::invalidOptions;
                    currentStatus = "Moving";
                }
                outputMutex.give();
            }

            //check cancellation, sensor health, and the single deadline shared by every stage
            Result check() const {
                if (admission != Result::settled)
                    return admission;
                if (owner != token || cancelled())
                    return Result::cancelled;
                if (!odometry::sample().healthy)
                    return Result::sensorFault;
                if (pros::millis() - start >= options.timeoutMs)
                    return Result::timedOut;
                return Result::settled; //means we can keep going here
            }

            //recheck ownership while locked before sending voltage to the motors
            bool output(DriveOutput value) {
                outputMutex.take();
                const bool permitted = owner == token && !cancelled();
                if (permitted) {
                    left_mg.move_voltage(static_cast<int>(std::lround(value.left)));
                    right_mg.move_voltage(static_cast<int>(std::lround(value.right)));
                }
                outputMutex.give();
                return permitted;
            }

            void brake() {
                outputMutex.take();
                if (token != 0 && owner == token)
                    brakeLocked();
                outputMutex.give();
            }

            //release ownership and report the result old commands cant brake a new owner
            Result finish(Result result) {
                outputMutex.take();
                if (token != 0 && owner == token) {
                    brakeLocked();
                    owner = 0;
                    currentStatus = resultName(result);
                }
                outputMutex.give();
                if (options.telemetry)
                    std::printf("motion,end,%s,%lu\n", resultName(result),
                                static_cast<unsigned long>(pros::millis() - start));
                return result;
            }
        };

        //run one straight-drive or turning stage each stage gets fresh pid state
        Result runStage(Command &command, bool driving, double target, bool shortest = false) {
            auto result = command.check();
            if (result != Result::settled)
                return result;
            if (!std::isfinite(target))
                return Result::invalidOptions;
            const auto start = odometry::sample();
            const auto &options = command.options;
            const auto &profile = driving ? options.distance : options.turn;
            const double maxVoltage = options.maxVoltage.value_or(
                driving ? config::distanceMaxVoltage : config::turnMaxVoltage);
            const double acceleration = options.acceleration.value_or(
                driving ? config::distanceAcceleration : config::turnAcceleration);
            PID primary(profile, !driving && shortest);
            PID heading(options.headingHold, true);
            ProfileSettler primarySettler, headingSettler;
            double previousControl = 0, previousCorrection = 0;
            double previousHeading = start.pose.theta;
            DriveOutput previous{0, 0};
            auto wake = pros::millis(), previousTime = wake;
            auto lastLog = wake - config::telemetryMs;
            while (true) {
                result = command.check();
                if (result != Result::settled) {
                    command.brake();
                    return result;
                }
                const auto now = pros::millis();
                const double dt =
                    now == previousTime ? config::loopMs / 1000.0 : (now - previousTime) / 1000.0;
                previousTime = now;
                const auto sample = odometry::sample();
                if (!sample.healthy) {
                    command.brake();
                    return Result::sensorFault;
                }

                //straight travel uses encoder distance; turning uses the accumulated field
                //heading
                const double measured =
                    driving ? config::distanceMeasurementSign *
                                  (sample.distance - start.distance)
                            : sample.pose.theta;
                const double error =
                    !driving && shortest ? wrapDegrees(target - measured) : target - measured;
                const double headingError = wrapDegrees(start.pose.theta - sample.pose.theta);
                const double headingSpeed = std::abs(sample.pose.theta - previousHeading) / dt;
                previousHeading = sample.pose.theta;

                //error needs to stay inside tolerance the whole settling time
                const bool primaryDone = primarySettler.update(error, profile, now);
                const bool headingDone =
                    headingSettler.update(headingError, options.headingHold, now);
                if (primaryDone && (!driving || headingDone)) {
                    command.brake();
                    return Result::settled;
                }

                //calculate pid outputs, mix forward/turn power, then limit voltage and
                //acceleration
                double control =
                    profileSlew(primary.update(error, dt), previousControl, profile.slew, dt);
                previousControl = control;
                // Overcome drivetrain friction when the turn nearly stops outside tolerance.
                // Preserve braking requests and let the PID settle normally inside tolerance.
                const double angleRemaining = std::abs(error);
                if (!driving && angleRemaining > profile.tolerance &&
                    angleRemaining <= config::turnMinVoltageRange &&
                    headingSpeed < config::turnMinVoltageSpeed && control * error > 0) {
                    const double minVoltage = std::min(config::turnMinVoltage, maxVoltage);
                    control = std::copysign(std::max(std::abs(control), minVoltage), control);
                }
                const double correction =
                    driving ? profileSlew(heading.update(headingError, dt), previousCorrection,
                                          options.headingHold.slew, dt)
                            : 0;
                previousCorrection = correction;
                // In-place turns and drive heading hold use independently tuned output signs.
                auto output = limitOutput(
                    driving ? config::distanceOutputSign * control : 0,
                    driving ? config::headingHoldOutputSign * correction
                            : config::clockwiseOutputSign * control,
                    maxVoltage);
                output.left = slew(output.left, previous.left, acceleration, dt);
                output.right = slew(output.right, previous.right, acceleration, dt);
                //pid outputs can exceed floating point range with invalid extreme settings
                if (!std::isfinite(output.left) || !std::isfinite(output.right)) {
                    command.brake();
                    return Result::invalidOptions;
                }

                //feed the actual limited output back to the integral anti-windup calculation
                const double appliedForward = (output.left + output.right) / 2;
                const double appliedTurn = config::clockwiseOutputSign *
                                           (output.left - output.right) / 2;
                primary.commit(driving ? config::distanceOutputSign * appliedForward : appliedTurn);
                if (driving)
                    heading.commit(appliedTurn);
                if (!command.output(output)) {
                    const auto reason = command.check();
                    return reason == Result::settled ? Result::cancelled : reason;
                }
                previous = output;
                if (options.telemetry && now - lastLog >= config::telemetryMs) {
                    const auto p = primary.terms(), h = heading.terms();
                    std::printf(
                        "motion,%s,t=%lu,target=%.3f,measured=%.3f,error=%.3f,"
                        "leftDelta=%.3f,rightDelta=%.3f,cmd=%.1f,P=%.1f,I=%.1f,D=%.1f,"
                        "headingError=%.3f,hP=%.1f,hI=%.1f,hD=%.1f,left=%.0f,right=%.0f,"
                        "x=%.2f,y=%.2f,applied=%.1f\n",
                        driving ? "distance" : "turn",
                        static_cast<unsigned long>(now - command.start), target, measured, error,
                        sample.leftDistance - start.leftDistance,
                        sample.rightDistance - start.rightDistance,
                        driving ? config::distanceOutputSign * control : control,
                        p.p, p.i, p.d, headingError, h.p, h.i, h.d, output.left, output.right,
                        sample.pose.x, sample.pose.y, driving ? appliedForward : appliedTurn);
                    lastLog = now;
                }
                pros::Task::delay_until(&wake, config::loopMs);
            }
        }

        //coordinate moves use separate turn and drive stages, stopping on the first failure
        Result pointStages(Command &command, double x, double y) {
            auto result = command.check();
            if (result != Result::settled)
                return result;
            if (!std::isfinite(x) || !std::isfinite(y))
                return Result::invalidOptions;
            auto pose = odometry::sample().pose;
            auto target = pointTarget(pose.x, pose.y, x, y);
            if (target.distance <= command.options.pointTolerance)
                return Result::settled;
            result = runStage(command, false, target.heading, true);
            if (result != Result::settled)
                return result;
            //recompute travel distance after the turn, since the robot might move a little during the turn
            pose = odometry::sample().pose;
            target = pointTarget(pose.x, pose.y, x, y);
            result = runStage(command, true, target.distance);
            if (result != Result::settled)
                return result;
            result = command.check();
            if (result != Result::settled)
                return result;
            pose = odometry::sample().pose;
            return std::hypot(x - pose.x, y - pose.y) <= command.options.pointTolerance
                       ? Result::settled
                       : Result::positionNotReached;
        }
    } //namespace

    // Human-readable result strings for motion status and telemetry.
    const char *resultName(Result result) {
        switch (result) {
        case Result::settled:
            return "Settled";
        case Result::timedOut:
            return "Timed out";
        case Result::cancelled:
            return "Cancelled";
        case Result::sensorFault:
            return "Sensor fault: restart required";
        case Result::positionNotReached:
            return "Position not reached";
        case Result::invalidOptions:
            return "Invalid motion options";
        }
        return "Unknown result";
    }

    //start position tracking and the independent disable/sensor-fault watchdog once
    bool initialize() {
        currentStatus = "Calibrating IMU";
        const bool ready = odometry::initialize();
        currentStatus = ready ? "Ready" : resultName(Result::sensorFault);
        initializationFinished = true;
        //independent watchdog also stops output if pros kills a movement task
        static pros::Task watchdog([] {
            while (true) {
                const bool fault = !odometry::sample().healthy;
                outputMutex.take();
                //recheck the mode under the output lock so a stale watchdog sample
                //cant revoke a driver takeover that just finished
                if (autonomousEnabled && (pros::competition::is_disabled() || fault)) {
                    autonomousEnabled = false;
                    owner = 0;
                    brakeLocked();
                    currentStatus = fault ? resultName(Result::sensorFault) : "Cancelled";
                }
                outputMutex.give();
                pros::delay(config::loopMs);
            }
        });
        return ready;
    }

    //revoke command ownership immediately, then brake both drive sides
    void stop() {
        outputMutex.take();
        owner = 0;
        brakeLocked();
        currentStatus = "Stopped";
        outputMutex.give();
    }

    void beginAutonomous(bool (*cancelRequested)()) {
        outputMutex.take();
        owner = 0;
        routeCancelRequested = cancelRequested;
        driverEnabled = false;
        autonomousEnabled = true;
        brakeLocked();
        currentStatus = "Autonomous";
        outputMutex.give();
    }

    //called when autonomous ends or the robot is disabled; revoke all motor access
    void endAutonomous() {
        outputMutex.take();
        autonomousEnabled = driverEnabled = false;
        routeCancelRequested = nullptr;
        owner = 0;
        brakeLocked();
        outputMutex.give();
    }

    //cancel autonomous ownership before enabling joystick control
    void driverTakeover() {
        endAutonomous();
        outputMutex.take();
        driverEnabled = true;
        currentStatus = "Driver control";
        outputMutex.give();
    }

    //apply the original tank-drive joystick curve while driver control owns the motors
    void tank(int left, int right) {
        outputMutex.take();
        if (driverEnabled && !pros::competition::is_disabled()) {
            left_mg.move(static_cast<int>(throttle_curve.curve(std::clamp(left, -127, 127))));
            right_mg.move(static_cast<int>(throttle_curve.curve(std::clamp(right, -127, 127))));
        }
        outputMutex.give();
    }

    //prevent a field-origin reset while an autonomous command is using the pose
    bool setPose(double x, double y, double heading) {
        outputMutex.take();
        const bool result = owner == 0 && odometry::setPose(x, y, heading);
        outputMutex.give();
        return result;
    }

    lemlib::Pose getPose() { return odometry::sample().pose; }

    const char *status() {
        if (!initializationFinished)
            return currentStatus.load();
        if (!odometry::sample().healthy)
            return resultName(Result::sensorFault);
        return currentStatus.load();
    }

    //public blocking movement commands: claim ownership, run stages, and always finish
    Result driveDistance(double inches, const Options &options) {
        Command command(options);
        return command.finish(runStage(command, true, inches));
    }

    Result turnToHeading(double degrees, const Options &options) {
        Command command(options);
        return command.finish(runStage(command, false, degrees, true));
    }

    //relative turns intentionally keep the full signed angle, even beyond one revolution
    Result turnBy(double degrees, const Options &options) {
        Command command(options);
        const auto result = command.check();
        if (result != Result::settled)
            return command.finish(result);
        return command.finish(runStage(command, false, odometry::sample().pose.theta + degrees));
    }

    Result moveToPoint(double x, double y, const Options &options) {
        Command command(options);
        return command.finish(pointStages(command, x, y));
    }

    //only attempt the final heading after reaching the point; verify position again afterward
    Result moveToPose(double x, double y, double heading, const Options &options) {
        Command command(options);
        if (!std::isfinite(heading))
            return command.finish(Result::invalidOptions);
        auto result = pointStages(command, x, y);
        if (result == Result::settled)
            result = runStage(command, false, heading, true);
        if (result == Result::settled) {
            result = command.check();
            const auto pose = odometry::sample().pose;
            if (result == Result::settled &&
                std::hypot(x - pose.x, y - pose.y) > options.pointTolerance)
                result = Result::positionNotReached;
        }
        return command.finish(result);
    }
} //namespace motion
