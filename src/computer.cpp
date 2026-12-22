#include "rw-config.h"
#include "munch/vars.hpp"
#include <cmath>

// Signnum function returns positive or negative one depending on the sign of the value
short sgn(auto value){
    if (value == 0){
        return 1;
    } else {
        return value/fabs(value);
    }
}

// Clamps the value to a max value
float clamp(auto value, auto max_value){
    short sign = sgn(value);
    if (fabs(value) > max_value){
        // Clamps to the negative value if value is negative
        return max_value * sign;
    } else {
        // Return the value if it is not needed to be clamped
        return value;
    }
}

void lowerLift(){
    usingLift = true;
    liftPosition = 0;
    for(int run_time = 0; run_time >= 500; run_time+=20){
        // Lower lift fully with one press
        if (liftLimit.get_value()==1){
            lift.brake();
            lift.set_zero_position_all(0);
            usingLift = false;
            break; // end function
        } else {
            lift.move(-127);
        }
        pros::delay(20);
    }
    lift.brake();
    usingLift = false;
}

void setLiftPos(short position){
    liftPosition = liftPositions[armSide][armHeight][position - 1];
}

// Angular pid tuning
Pid_Tuning headingPid{4.0, 0.8, 0.22}; //old: {4.0, 0.3, 7.0};
// Pid tuning for turning to a point
Pid_Tuning pointTurnTuning{1.75, 0.3, 0.3};
// Pid tuning for turning to a point while in motion
Pid_Tuning moveTurnTuning{1.0, 0.0, 0.0};
// Linear pid tuning
Pid_Tuning linearPid{10.0, 0.3, 6.0}; // old: {12.0, 0.15, 5.6}
// Vision pid tuning
Pid_Tuning visionTuning{2.0, 0.0, 0.0};

// int turnToPointCounts = 0;
// // Convert heading offset to degrees and move as standard heading
// void turnToPoint(float x, float y, int timeout, const char * comment, bool instantTimeout){
//     printf("    turnToPoint %i // %s \n", turnToPointCounts, comment);
//     // Declare local variables
//     float error =0, prevError =0, derivative =0, integral =0, output;
//     const float INTEGRAL_CAP = 25/headingPid.ki; // this prevents integral windup
//     const float INTEGRAL_RANGE = 5.0; // this is max error to where integral can kick in
//     const float VISION_RANGE = 15.0; // this is the max error to where the vision can guide the robot (10 degrees)
//     const float DERIVATIVE_INTEGRAL_RANGE = 360; // this is the rate of change where integral can kick in 360 essentially disables it
//     const bool END_CONDITION = true; // This allows the function to end via end condition
//     const float EXIT_RANGE = 2; // This is the range of error +- that the control loop will end
//     const short EARLY_EXIT_TIME = 100; // this is how many ms the robot will wait to settle
//     short run_time = 0; // counts for the function timeout
//     short zero_time; // stores the time for end condition
//     bool timing = false; // leave this be



//     // This is the start of the loop
//     while (run_time <= timeout){
//         // Get the heading the robot needs to turn to in radians
//         double pointTheta = atan2(y - global.y, x - global.x); // translate robot to (0,0)
//         tempTheta = pointTheta * (180/M_PI);
//         // This wraps pointTheta so that it is within [0, 2pi)
//         if (pointTheta < 0){ // if pointTheta is negative
//             pointTheta = (2*M_PI) + pointTheta;
//         }
//         double currentHeading = global.theta.wrapped; // get odometry heading
        
//         // Calculate pid
//         error = atan2(sin(pointTheta - currentHeading), cos(pointTheta - currentHeading)) * (180/M_PI); // convert to degrees
//         tempError = error;
//         derivative = imu.get_gyro_rate().z; // get velocity of imu
//         if (fabs(error) < INTEGRAL_RANGE){
//             if (fabs(derivative) < DERIVATIVE_INTEGRAL_RANGE){
//                 integral += error;
//             }
//         }
//         // Clamp to prevent an extremely large integral wind up.
//         integral = clamp(integral, INTEGRAL_CAP);
//         float output = error * pointTurnTuning.kp + integral * pointTurnTuning.ki + derivative * pointTurnTuning.kd;

//         // This is the deadband of output power
//         if (fabs(error)< 0.5){
//             output = 0;
//         }

//         // Set motor voltage
//         leftMotors.move(-output);
//         rightMotors.move(output);

//         // Check end condition
//         if (END_CONDITION) {
//             if (fabs(error) < EXIT_RANGE) {
//                 // Exit immediately if instantTimeout is enabled
//                 if (instantTimeout) {
//                     leftMotors.brake();
//                     rightMotors.brake();
//                     break;
//                 }

//                 // Start timer on the first loop inside EXIT_RANGE
//                 if (zero_time == 0) {
//                     zero_time = run_time;
//                 }

//                 // Check if it has stayed in range long enough
//                 if (run_time - zero_time >= EARLY_EXIT_TIME) {
//                     leftMotors.brake();
//                     rightMotors.brake();
//                     printf("!!!! Robot successfully ended within exit range!\n");
//                     break;
//                 }
//             } else {
//                 // Reset timer if the robot overshoots or leaves EXIT_RANGE
//                 zero_time = 0;
//             }
//         } 
//         run_time += 20;
//         pros::delay(20); // delay to save resources
//     }

//     // Add feedback in the terminal
//     printf("Robot turned to %f degrees in %i ms \n", global.theta.degrees, run_time);
//     printf("Setpoint was (%.2f, %.2f)\n", x, y);
//     printf("Robot was off by %f degrees \n", error);
//     printf("\n"); // newline for terminal formatting
// }

// int moveToPointCounts = 0;
// // Turn and move towards the point
// void moveToPoint(float x, float y, int maxSpeed, int timeout, const char * comment, bool instantTimeout){
//     printf("    moveToPoint %i // %s \n", moveToPointCounts, comment);
//     // Declare local variables
//     float prevHeading=0, error =0, prevError =0, derivative =0, integral =0, output;
//     const float ANGULAR_INTEGRAL_CAP = 25/headingPid.ki; // this prevents integral windup
//     const float ANGULAR_INTEGRAL_RANGE = 5.0; // this is max error to where integral can kick in
//     const float LINEAR_INTEGRAL_CAP = 25/linearPid.ki;
//     const float LINEAR_INTEGRAL_RANGE = 5.0;
//     const float VISION_RANGE = 15.0; // this is the max error to where the vision can guide the robot (10 degrees)
//     const bool END_CONDITION = true; // This allows the function to end via end condition
//     const float EXIT_RANGE = 0.7; // This is the range of error +- that the control loop will end
//     const short EARLY_EXIT_TIME = 100; // this is how many ms the robot will wait to settle
//     short run_time = 0; // counts for the function timeout
//     short zero_time; // stores the time for end condition
//     bool timing = false; // leave this be

//     // Get both legs of the triangle
//     float a = (y-global.y);
//     float b = (x-global.x);

//     // Get the distance that needs to be traveled with pythagoras therom
//     double setPoint = sqrt(a*a + b*b); // #pythagoras therom
//     double encoderZero = getDriveDistance(); // gets drive distance in inches

//     // This is the start of the loop
//     while (run_time <= timeout){
//         // Get the heading the robot needs to turn to in radians
//         double pointTheta = atan2(y - global.y, x - global.x); // translate robot to (0,0)
//         // This wraps pointTheta so that it is within [0, 2pi)
//         if (pointTheta < 0){ // if pointTheta is negative
//             pointTheta = (2*M_PI) + pointTheta;
//         }
//         double currentHeading = global.theta.wrapped; // get odometry heading

//         // Calculate angular pid
//         error = atan2(sin(pointTheta - currentHeading), cos(pointTheta - currentHeading)) * (180/M_PI); // convert to degrees
//         derivative = -imu.get_gyro_rate().z; // get velocity of imu
//         if (fabs(error) < ANGULAR_INTEGRAL_RANGE){
//             integral += error;
//         }
//         // Clamp to prevent an extremely large integral wind up.
//         integral = clamp(integral, ANGULAR_INTEGRAL_CAP);
//         float angularOutput = error * moveTurnTuning.kp + integral * moveTurnTuning.ki + derivative * moveTurnTuning.kd;
//         // This is the deadband of output power
//         if (fabs(error)< 0.5){
//             angularOutput = 0;
//         }

//         // Get linear distance with wheel encoders
//         double distance = getDriveDistance() - encoderZero;

//         // Calculate linear pid
//         error = setPoint - distance;
//         derivative = error - prevError; // get negative velocity
//         prevError = error; // store prev error
//         if (fabs(error) < LINEAR_INTEGRAL_RANGE){
//             integral += error;
//         }
//         // Clamp to prevent an extremely large integral wind up.
//         integral = clamp(integral, LINEAR_INTEGRAL_CAP);
//         // Calculate linear output
//         float linearOutput = error * linearPid.kp + integral * linearPid.ki + derivative * linearPid.kd;
//         float maxTurn = maxSpeed;
//         if (fabs(error) < 1.5){
//             maxTurn = 0; // cut turning power when close to target
//         } else if (fabs(error) <10){
//             // Proportionately reduce turn power when approaching to target
//             maxTurn = 127 * (fabs(error)/10);
//         }
//         linearOutput = clamp(linearOutput, maxSpeed);
//         angularOutput = clamp(angularOutput, maxTurn);

//         // Set motor voltage
//         leftMotors.move(linearOutput - angularOutput);
//         rightMotors.move(linearOutput + angularOutput);

//         // Check end condition
//         if (END_CONDITION) {
//             if (fabs(error) < EXIT_RANGE) {
//                 // Exit immediately if instantTimeout is enabled
//                 if (instantTimeout) {
//                     leftMotors.brake();
//                     rightMotors.brake();
//                     break;
//                 }

//                 // Start timer on the first loop inside EXIT_RANGE
//                 if (zero_time == 0) {
//                     zero_time = run_time;
//                 }

//                 // Check if it has stayed in range long enough
//                 if (run_time - zero_time >= EARLY_EXIT_TIME) {
//                     leftMotors.brake();
//                     rightMotors.brake();
//                     printf("!!!! Robot successfully ended within exit range!\n");
//                     break;
//                 }
//             } else {
//                 // Reset timer if the robot overshoots or leaves EXIT_RANGE
//                 zero_time = 0;
//             }
//         } 

//         run_time += 20; // increase timer
//         pros::delay(20); // delay to save resources
//     }
//     leftMotors.brake();
//     rightMotors.brake();
// }

// // Linear pid to drive in a direct line
// int driveForCounts = 0; // used for debugging routes
// void driveFor(float setpoint, int maxSpeed, int timeout, const char * comment, float addToExitRange, bool instantTimeout){
//     driveForCounts +=1;
//     printf("    driveFor %i // %s\n", driveForCounts, comment);
//     // Declare local variables
//     float prevHeading=0, error = 0, prevError = 0, derivative = 0, integral = 0;
//     const float INTEGRAL_CAP = 25/linearPid.ki; // this prevents integral windup
//     const int INTEGRAL_RANGE = 3; // this is the error range that integral kicks in
//     const float DERIVATIVE_INTEGRAL_RANGE = 2.0; // this is the rate of change where integral can kick in
//     bool END_CONDITION = true; // This allows the function to end via end condition
//     const float EXIT_RANGE = 0.5 + addToExitRange; // This is the range of error +- that the control loop will end
//     const short EARLY_EXIT_TIME = 100; // robot will exit if settled for 100ms
//     int run_time = 0; // this counts for the timeout exit condition
//     short zero_time = 0; // this stores the time for the exit condition
//     bool timing = false;

//     float origin = getDriveDistance();

//     while (run_time < timeout){
//         // Get sensor values
//         float verticalDist = getDriveDistance();
//         float distance = verticalDist - origin;
//         xDistance = distance; // this is for printing on the controller

//         // Get error
//         error = setpoint - distance;
//         // Get derivative
//         derivative = prevError - error;
//         // Get integral
//         if (fabs(error) < INTEGRAL_RANGE){
//             if (fabs(derivative) < DERIVATIVE_INTEGRAL_RANGE){
//                 integral += error;
//             }
//         }
//         // Clamp to prevent an extremely large integral wind up.
//         integral = clamp(integral, INTEGRAL_CAP);
//         // zero integral when it crosses 0;
//         if (fabs(error) < 0.05){
//             integral = 0;
//         }

//         // Perform main calculation
//         float output = linearPid.kp*error + linearPid.ki*integral + linearPid.kd*derivative;
//         clamp(output, maxSpeed); // prevent extremely large values

//         int leftPower = clamp(output, maxSpeed);
//         int rightPower = clamp(output, maxSpeed);

//         // Set the motor voltage
//         leftMotors.move(leftPower);
//         rightMotors.move(rightPower);

//         // Check end condition
//         if (END_CONDITION){
//             if (timing){
//                 // starts timer if not already started
//                 if (zero_time > 0) zero_time = run_time;
//             }
//             if (fabs(error) < EXIT_RANGE){
//                 timing = true;
//                 if (run_time - zero_time >= EARLY_EXIT_TIME){
//                     if (fabs(error) < EXIT_RANGE){
//                         // Stop motors and end the loop
//                         leftMotors.brake();
//                         rightMotors.brake();
//                         printf("!!!! Robot successfully ended within exit range!\n");
//                         break;
//                     }
//                 } else {
//                     timing = false;
//                     zero_time = 0; // reset time origin
//                 }
//             }
//         }

//         pros::delay(20);
//         run_time += 20;
//     }
//     // Add feedback in the terminal
//     printf("Robot drove %f inches in %i ms \n", setpoint - error, run_time);
//     printf("Setpoint was %.3f inches\n", setpoint);
//     printf("Robot was off by %f inches \n", error);
//     printf("\n"); // newline for terminal format

//     // Stop motors if code times out
//     leftMotors.brake();
//     rightMotors.brake();
// }

// This is the pid tuning for the lift
Pid_Tuning liftTuning = {1.0, 0.0, 0.0};
// This controls the lift position in a task
float controlLift(float setPoint){
    // Declare local variables
    float error, prevError, derivative, integral;
    const float INTEGRAL_CAP = 25/liftTuning.ki; // this prevents integral windup
    const int INTEGRAL_RANGE = 100; // this is the error range that integral kicks in
    const float DERIVATIVE_INTEGRAL_RANGE = 2.0; // this is the rate of change where integral can kick in

    // This is the raw distance the lift needs to travel
    error = setPoint - lift.get_position();
    derivative = error - prevError;
    // Get integral
    if (fabs(error) < INTEGRAL_RANGE){
        if (fabs(derivative) < DERIVATIVE_INTEGRAL_RANGE){
            integral += error;
        }
    }
    // Clamp to prevent an extremely large integral wind up.
    integral = clamp(integral, INTEGRAL_CAP);
    // zero integral when it crosses 0;
    if (fabs(error) < 0.05){
        integral = 0;
    }

    float output = liftTuning.kp*error + liftTuning.ki*integral + liftTuning.kd*derivative;
    return clamp(output, maxLiftSpeed); // This is used in task_manager
}

// This is the pid tuning for the lift
Pid_Tuning armTuning = {0.2, 0.0, 0.15};
// This controls the lift position in a task
float controlArm(float setPoint){
    // Declare local variables
    float error, derivative, integral;
    static float prevError = 0;
    const float INTEGRAL_CAP = 25/armTuning.ki; // this prevents integral windup
    const int INTEGRAL_RANGE = 100; // this is the error range that integral kicks in
    const float DERIVATIVE_INTEGRAL_RANGE = 2.0; // this is the rate of change where integral can kick in

    // This is the raw distance the lift needs to travel
    error = setPoint - armPot.get_value();
    derivative = error - prevError;
    prevError = error;
    // Get integral
    if (fabs(error) < INTEGRAL_RANGE){
        if (fabs(derivative) < DERIVATIVE_INTEGRAL_RANGE){
            integral += error;
        }
    }
    // Clamp to prevent an extremely large integral wind up.
    integral = clamp(integral, INTEGRAL_CAP);
    // zero integral when it crosses 0;
    if (fabs(error) < 0.05){
        integral = 0;
    }

    float output = armTuning.kp*error + armTuning.ki*integral + armTuning.kd*derivative;
    return clamp(output, maxArmSpeed); // This is used in task_manager
}

// This is the pid tuning for the toggles
Pid_Tuning rollerTuning = {0.4, 0.0, 0.0};
// This controls the roller position for modular pull toggles
float controlRoller(float setPoint){
    // Declare local variables
    float error, prevError, derivative, integral;
    const float INTEGRAL_CAP = 25/rollerTuning.ki; // this prevents integral windup
    const int INTEGRAL_RANGE = 100; // this is the error range that integral kicks in
    const float DERIVATIVE_INTEGRAL_RANGE = 2.0; // this is the rate of change where integral can kick in

    // This is the raw distance the lift needs to travel
    error = setPoint - roller.get_position();
    derivative = error - prevError;
    // Get integral
    if (fabs(error) < INTEGRAL_RANGE){
        if (fabs(derivative) < DERIVATIVE_INTEGRAL_RANGE){
            integral += error;
        }
    }
    // Clamp to prevent an extremely large integral wind up.
    integral = clamp(integral, INTEGRAL_CAP);
    // zero integral when it crosses 0;
    if (fabs(error) < 0.05){
        integral = 0;
    }

    float output = rollerTuning.kp*error + rollerTuning.ki*integral + rollerTuning.kd*derivative;
    return clamp(output, 127); // This can limit the force of the motor
}