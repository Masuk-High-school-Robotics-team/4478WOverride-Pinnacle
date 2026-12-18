#include "devices.hpp"
#include "lemlib/driveCurve.hpp"

pros::Controller controller1(pros::E_CONTROLLER_MASTER);

pros::MotorGroup right_mg({2, -21}, pros::MotorGearset::blue);
pros::MotorGroup left_mg({3, -13}, pros::MotorGearset::blue);

pros::adi::Pneumatics claw('C', false);
pros::MotorGroup lift({6, -17, 8, -15}, pros::MotorGearset::green, pros::MotorUnits::degrees);
pros::MotorGroup toggle({7, -9});
pros::Imu imu(11);

lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);
