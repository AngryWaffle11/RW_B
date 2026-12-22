/**
 * @file vars.hpp
 * @author Logan Glover loganglover11@outlook.com
 * @brief declare all public variables and storage containers here.
 * @version 0.1
 * @date 2026-08-12
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include "main.h" // IWYU pragma: keep
#include "pros/ai_vision.h"
#include "pros/ai_vision.hpp"
#include "pros/misc.h"
#include "pros/misc.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"

// Global definitions
struct Angle {
    float radians; // scaled unwrapped theta in radians
    float average; // average heading gathered from odometry in radians
    float degrees; // scaled unwrapped theta in degrees
    float wrapped; // wrapped heading in radians: [0, 2pi)
};
struct Position {
    float x;
    float y;
    Angle theta;
};
struct Pid_Tuning {
    float kp;
    float ki;
    float kd;
    float slew; // slew is an acceleration cap
};

// Define the controller
inline pros::Controller master(pros::E_CONTROLLER_MASTER);

// Define the drivetrain motors
//inline pros::MotorGroup leftMotors({-8, -9, -10});
//inline pros::MotorGroup rightMotors({5, 6, 7});
// Define imu
//inline pros::Imu imu(21);
// Define variables related to the drivetrain specs
// TODO - change this to a real value later
//inline float trackWidth = 9;

// Define subsystem motors
//inline pros::MotorGroup lift({19, -20});
//inline pros::Motor arm(11);
//inline pros::Motor roller(18);

// Define pneumatics
//inline pros::adi::Pneumatics claw('b', false);
//inline pros::adi::Pneumatics wrist('a', false);

// Define Odometers
//inline pros::Rotation verticalPod(11);
//inline pros::Rotation horizontalPod(4);

// Define v5 sensors
inline pros::Distance clawProx(12);
inline pros::Optical toggle(16);

// Define 3 wire sensors
inline pros::adi::Potentiometer armPot('c');
inline pros::adi::Button liftLimit('h');

// Define variables related to vision sensor
inline short camCenterX = 135;
inline pros::AIVision clawCam(15);
inline pros::aivision_color_s yellow_pin(1, 166, 146, 83, 15, 0.9);
inline pros::aivision_color_s red_pin(2, 129, 14, 14, 10, 0.74);
inline pros::aivision_color_s blue_pin(3, 12, 90, 132, 15, 0.38);
inline pros::aivision_code_s red_yellow(2, 1);
inline pros::aivision_code_s blue_yellow(3, 1);

// Define globals used in odometry
inline Position global = {0, 0, 0};
inline const Position frontClaw = {9, 0, 0}; // claw offset in the robot's local frame
inline const Position rearClaw = {6, 0, 0}; // rear claw offset in the robot's local frame
inline const float IMU_SCALE = 1.0082; // scales the imu to correct drift
inline const double DRIVETRAIN_TRACKING_CONSTANT = 28/1098.033; // This converts drive encoder ticks to inches
inline double xDistance;

// Define colors used for the gui
inline lv_color_t CHERRY_PINK = lv_color_hex(0xFFB7C5);
inline lv_color_t IRON = lv_color_hex(0x48494B);
// Other variables used for the gui
inline short updateDelay = 50; // this is how many milliseconds until next gui update

// Define variables used for control tasks
inline bool armHeight = 0, armSide = 0; // used in task manager for arm and wrist control
inline bool armControllerActive = true;
inline float liftPosition = 0;
inline float armPosition = 0;
inline short maxLiftSpeed = 127;
inline short maxArmSpeed = 127;
inline int liftPositions[2][2][4] = 
{
{{220, 900, 1400, 1808}, {510, 1050, 1550, 1808}},
{{220, 842, 1350, 1808}, {650, 1180, 1630, 1808}}
};
inline short liftSpeed = 127; // controls the automated lift control speeds
inline bool usingLift = false; // is active when the lift is resetting
inline short togglePosition = 515;
inline bool openClaw; // is active when the claw is toggled to be open
inline bool clawInUse = false; // is active when the claw is being opened via driver
inline short visionCorrection = 0; // This is the voltage the robot uses to correct steering from vision guidance
inline const int TURN_SPEED = 211; // this is the angular speed cap the robot can turn in driver in degrees/sec
inline float angularVoltage, inputVelocity; // this is used in driver control to store the capped robot voltage

// Movement macro variables - all of these should start false
inline bool enableSkillsMacro = false;

// Define misc globals
inline bool driverControl = false; // ends tasks that take control from the driver
inline bool SKILLS = false; // this is for macro based things that use skills
inline short autonIndex = 1; // this is the index of the currently selected autonomous

// Temporary variables
inline Pid_Tuning temporary = {4.0, 0.8, 0.22}; // used for active tuning
inline double tempTheta = 0;
inline double tempError = 0;

// 4, 1, 0.33
inline float currentthingi = 0;
inline float moretemp = 0;
inline float temperror = 0;