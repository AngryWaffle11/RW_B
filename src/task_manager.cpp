
#include "munch/computer.hpp"
#include "munch/vars.hpp"
#include "rw-config.h"

// This controls the lift separately from the rest of the code
int lift_controller(){
    // setpoint: 225
    while (true){
        while (!usingLift){
            // Get pid output
            float output = controlLift(liftPosition);
            // Set motor power
            lift.move(output);

            // Delay lets robot use resources somewhere else
            pros::delay(20);
        }
        pros::delay(20);
    }

    return 0;
}

int arm_controller(){
    arm.set_zero_position(0);
    // This stores each state in a way that can easily be accessed by boolean variables
    int armPositionIndex[2][2] = {{206, 1700}, {3800, 2260}};

    while (true){ // loop is active all the time
        // 0, 750, 1164, 2000
        // Determine arm position
        if (armControllerActive){ // can be disabled for more specific positions
            // Access the arm position from the index based off of booleans
            armPosition = armPositionIndex[armSide][armHeight];
        }
        // Get pid output
        float output = controlArm(armPosition);
        // Set motor power
        arm.move(output);

        pros::delay(20);
    }
    return 0;
}

// This controls the wrist separately on a slight delay to save air pressure
int wrist_controller(){
    // This stores each state in a way that can easily be accessed by boolean variables
    int armPositionIndex[2][2] = {{0, 1020}, {2720, 1500}};
    // Stores all possible positions of the wrist in a way that can be easily accessed with booleans
    int wristPositionIndex[2][2] = {{0, 1}, {1, 0}};
    while (true){ // always active
        wrist.set_value(wristPositionIndex[armSide][armHeight]);
        pros::delay(50);
    }
    return 0;
} 

// This controls the roller when the modular pull toggles are on
int toggle_controller(){
    // Only activate while running skills
    while(true){
        if (SKILLS){
            float output = controlRoller(togglePosition);
            roller.move(output);
        }

        pros::delay(50);
    }
    return 0;
}

// Listens for commands and performs actions with the claw autonomously
int claw_controller(){
    // Only active during autonomous
    while (!driverControl){
        // When openClaw is set to true, this sets and forgets the voltage
        if (openClaw){
            printf("  opening claw... \n");
            claw.extend();
            while (openClaw){
                pros::delay(50);
            }
        }

        pros::delay(50);
    }

    return 1;
}

// This helps the robot pick up pins easily
// It includes vision tracking to turn the robot to the target
int claw_assist(){
    while (!driverControl){
        // Check to see if the claw is open first
        if (openClaw && !clawInUse){
            printf("  Claw searching for objects \n");
            // Check to see if a pin is inside the claw
            if (clawProx.get_distance() < 40){
                printf("  Object detected within claw. Closing claw...\n");
                claw.retract(); // intake with the claw for a short time
                openClaw = false; // yeild control back to the driver
                printf("  Claw closed!\n");
            }
        }

        pros::delay(50);
    }
    return 1;
}



// This starts every task according to need
void start_task_manager(){
    pros::Task LIFT_CONTROLLER(lift_controller);
    pros::Task ARM_CONTROLLER(arm_controller);
    pros::Task WRIST_CONTROLLER(wrist_controller);

    pros::Task TOGGLE_CONTROLLER(toggle_controller);
    pros::Task CLAW_ASSIST(claw_assist);
    pros::Task CLAW_CONTROLLER(claw_controller);
}