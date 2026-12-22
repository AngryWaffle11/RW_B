#pragma once
#include "rw/api.h"
#include "pros/adi.hpp"

// Your own devices (besides the ones RW uses, which are in rw/devices.h), defined in src/rw-config.cpp
extern pros::Motor intake_motor;
extern pros::Distance intake_distance;

extern pros::MotorGroup lift;
extern pros::Motor arm;
extern pros::Motor roller;
extern pros::adi::Pneumatics claw;
extern pros::adi::Pneumatics wrist;

// Your autonomous routines (src/rw-autons.cpp). Add each one to the selector in src/rw-user.cpp
void exampleAuton();
void exampleAuton2();
void asyncExample();
void pathExample();
void profiledExample();

// Called from src/main.cpp (src/rw-user.cpp)
void runPreAutonomous();
void runAutonomous();
void runDriver();
