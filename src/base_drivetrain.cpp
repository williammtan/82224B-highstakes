#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/asset.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include <cstddef>

std::string TEAM_COLOR = "blue";

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-1, -2, -3},
                            pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({4, 5, 6}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// pneumatics

// pros::adi::AnalogOut clamp_pneumatic = pros::adi::AnalogOut('A');
// pros::adi::AnalogOut doinker_pneumatic = pros::adi::AnalogOut('B');


// pros::adi::Pneumatics clamp_pneumatic('a', false);
// pros::adi::Pneumatics doinker_pneumatic('b', false);

// // motors

// pros::Motor intake_roller = pros::Motor(7);
// pros::Motor intake_chain = pros::Motor(8);
// pros::Motor lady_brown = pros::Motor(9);

// 

// pros::adi::AnalogIn encoder({'C', 'D'});
// pros::adi::Encoder encoder ('C', 'D');

// pros::Optical optical(11);


// // Inertial Sensor on port 10
// pros::Imu imu(15);

// // tracking wheels
// // horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
// pros::Rotation horizontalEnc(20);
// // vertical tracking wheel encoder. Rotation sensor, port 11, reversed
// pros::Rotation verticalEnc(-11);
// // horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
// // vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
// lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              13, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              450, // drivetrain rpm is 450
                              2 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            3, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(2, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             10, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
// lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
//                             nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
//                             &horizontal, // horizontal tracking wheel
//                             nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
//                             &imu // inertial sensor
// );

// lemlib::OdomSensors sensors(nullptr, nullptr, nullptr,nullptr,&imu);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);


// CONTROL VARS
// bool clampActivated = false;
// bool doinkerActivated = false;
// int intakeIdx = 0;

// int ladyBrownIdx = 0;
// int ladyBrownAngles[5] = {0, -11, -100, -13, -180}; // Need calibration
// int ladyBrownTolerance = 1;
// double ladyBrownSlowingK = 3;
// bool freeRotation = false;
// bool sorting = false;

// void clampToggle() {
//   clampActivated = !clampActivated;
//   clamp_pneumatic.set_value(clampActivated);
// }

// void doinkerToggle() {
//   doinkerActivated = !doinkerActivated;
//   doinker_pneumatic.set_value(doinkerActivated);
// }

// void setIntake(int value, bool toggle = false) {
//   if(toggle && value == intakeIdx) {
//     value = 0; // if toggle is activated and button is pressed again, stop.
//   }
//   if(value == 1) {
//     intake_chain.move(100);
//     intake_roller.move(100);
//   } else if(value == 0) {
//     intake_chain.move(0);
//     intake_roller.move(0);
//   } else if(value == -1) {
//     intake_roller.move(-100);
//     intake_chain.move(-100);
//   }
//   intakeIdx = value;
// }

// void unarmLadyBrown() {
//   freeRotation = false;
//   ladyBrownIdx = 0;
//   lady_brown.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
// }

// void armLadyBrown() {
//   // pros::lcd::print(0, "ARM"); // x
//   freeRotation = false;
//   // Places lady brown in arm position
//   // Brain.Screen.print("S");
// //   lady_brown.setVelocity(15.0, percent);
//   lady_brown.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
//   ladyBrownIdx = 1;
// }

// void scoreLadyBrown() {
// //   LadyBrown.setVelocity(40.0, percent);
//   freeRotation = false;
//   ladyBrownIdx = 2;
//   setIntake(0);
// }


// void scorescoreLadyBrown() {
//   // pros::lcd::print(0, "ARM"); // x
//   freeRotation = false;
//   // Places lady brown in arm position
//   // Brain.Screen.print("S");
// //   lady_brown.setVelocity(15.0, percent);
//   lady_brown.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
//   ladyBrownIdx = 4;
// }

// void rotateLadyBrown() {
//   if(freeRotation) {
//     return;
//   }


//   int error = encoder.get_value() - ladyBrownAngles[ladyBrownIdx];
  
//   double velocity = ladyBrownSlowingK * (error*1.0);
//   // pros::lcd::print(3, "X: %f", velocity); // x
//   lady_brown.move(velocity);
// }


// void ringThrower() {
//   sorting = true;
//   pros::delay(230);
//   setIntake(-1);
//   pros::delay(400);
//   setIntake(1);
//   sorting = false;
// }

// void slammer() {
//   ladyBrownIdx = 3;
//   int n=3;
//   for(int i=0;i<n;i++) {
//     setIntake(-1);
//     pros::delay(100);
//     setIntake(1);
//     pros::delay(200);
//   }
//   setIntake(0);
// }

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    // chassis.calibrate(); // calibrate sensors
    // encoder.reset();

    // pros::Task ladyBrownTask([&]() {
    //     while (true) {
    //         rotateLadyBrown();
            
    //         // delay to save resources
    //         pros::delay(10);
    //     }
    // });

    // pros::Task colorSort([&]() {
    //   while(true) {
    //     // COLOR SORT
    //     if(optical.get_proximity() > 200 && !sorting) {
    //       double hue = optical.get_hue();
    //       if(hue > 90 && hue < 200 && TEAM_COLOR == "red") {
    //         // blue
    //         pros::lcd::print(5, "BLUE");
    //         pros::Task screenTask(ringThrower);
    //         // sorting = true;
    //       } else if (hue < 30 && TEAM_COLOR == "blue") {
    //         //red
    //         pros::lcd::print(5, "RED");
    //         pros::Task screenTask(ringThrower);
    //         // sorting = true;
    //       }
    //     }
    //     pros::delay(10);
    //   }
    // });

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    // pros::Task screenTask([&]() {
    //     while (true) {
    //         // print robot location to the brain screen
    //         pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
    //         pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
    //         pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
    //         // log position telemetry
    //         lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
    //         // delay to save resources
    //         pros::delay(50);
    //     }
    // });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function

// ASSET(n1_txt)
ASSET(n1_txt);
ASSET(test_txt);
ASSET(n2_txt);
ASSET(nb1_txt);
ASSET(nb2_txt);

#define DEGS_PER_INCH (480.0 / (2.75 * M_PI))

// void straight(double inches, int speed) {
//   // double ticks = inches * DEGS_PER_INCH;
//   double ticks = inches;
//     // double reference = rightMotors.get_position();
//     leftMotors.move_relative(ticks, speed);
//     rightMotors.move_relative(ticks, speed);

//     // while ( !((reference + tickdistance) < right_motor_group.get_position()) && (right_motor_group.get_position() < (reference + tickdistance+5))) {
//     //     pros::delay(5);
//     // }
// }

// void rotate(double inches, int speed) {
//   // double ticks = inches * DEGS_PER_INCH;
//   double ticks = inches;
//     leftMotors.move_relative(-ticks, speed);
//     rightMotors.move_relative(ticks, speed);

//     // while ( !((reference + tickdistance) < right_motor_group.get_position()) && (right_motor_group.get_position() < (reference + tickdistance+5))) {
//     //     pros::delay(5);
//     // }
// }

// void pos_red() {
//   straight(-4.7, 200);
//   pros::delay(1500);
//   clampToggle();
//   pros::delay(500);
//   rotate(1.2, 100);
//   setIntake(1);
//   pros::delay(1500);
//   straight(4, 200);
//   pros::delay(2000);
//   straight(-6, 200);
// }

// void neg_blue() {
//   straight(-4.5, 200);
//   pros::delay(1500);
//   clampToggle();
//   pros::delay(500);
//   rotate(-1, 100);
//   setIntake(1);

//   //working

//   pros::delay(500);
//   straight(2.5, 200);

//   pros::delay(1500);
//   rotate(-1.2, 100);
//   pros::delay(700);
//   straight(1.5, 100);

//   pros::delay(1500);
//   straight(-0.7, 200);

//   pros::delay(1500);
//   rotate(-0.5, 100);
//   pros::delay(700);
//   straight(0.9, 200);

//   // pros::delay(1500);
//   // rotate(-1, 100);

//   // pros::delay(500);
//   // straight(0.5, 100);
  


//   // straight(11, 50);
//   // rotate(120, 50);
//   // straight(5, 50);
//   // pros::delay(1000);
//   // straight(-1, 50);
//   // rotate(20, 50);
//   // straight(1.5, 50);


//   // chassis.setPose(58.392, 46.195, 100);
//   // chassis.follow(nb1_txt, 15, 15000, true);
//   // clampToggle();
//   // setIntake(1);
//   // chassis.follow(nb2_txt, 15, 15000, true);
// }

// void neg_blue_correct() {
//   straight(-4.5, 200);
//   pros::delay(1500);
//   clampToggle();
//   pros::delay(500);
//   rotate(1, 100);
//   setIntake(1);

//   //working

//   pros::delay(500);
//   straight(2.5, 200);

//   pros::delay(1500);
//   rotate(1.2, 100);
//   pros::delay(700);
//   straight(1.5, 100);

//   pros::delay(1500);
//   straight(-0.7, 200);

//   pros::delay(1500);
//   rotate(0.5, 100);
//   pros::delay(700);
//   straight(0.9, 200);
// }


// void red_pos() {
//   //  armLadyBrown();
//   //  setIntake(1);
//   //  pros::delay(1500);
//    scorescoreLadyBrown(); 
//    pros::delay(3000);

//    straight(-5, 200);
//    pros::delay(2000);
//    clampToggle();

// }


/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
  // pos_red();
//   neg_blue_correct();
    // chassis.setPose(-23.706, 23.433, 86.672);
    // chassis.follow(n1_txt, 15, 15000, true);
    // clampToggle();
    // setIntake(1);
    // chassis.follow(n2_txt, 15, 15000, true);

    // chassis.moveToPose(20, 15, 90, 4000);
    // chassis.follow(example_txt, 15, 15000,true);
    // // Move to x: 20 and y: 15, and face heading 90. Timeout set to 4000 ms
    // chassis.moveToPose(20, 15, 90, 4000);
    // // Move to x: 0 and y: 0 and face heading 270, going backwards. Timeout set to 4000ms
    // chassis.moveToPose(0, 0, 270, 4000, {.forwards = false});
    // // cancel the movement after it has traveled 10 inches
    // chassis.waitUntil(10);
    // chassis.cancelMotion();
    // // Turn to face the point x:45, y:-45. Timeout set to 1000
    // // dont turn faster than 60 (out of a maximum of 127)
    // chassis.turnToPoint(45, -45, 1000, {.maxSpeed = 60});
    // // Turn to face a direction of 90º. Timeout set to 1000
    // // will always be faster than 100 (out of a maximum of 127)
    // // also force it to turn clockwise, the long way around
    // chassis.turnToHeading(90, 1000, {.direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 100});
    // // Follow the path in path.txt. Lookahead at 15, Timeout set to 4000
    // // following the path with the back of the robot (forwards = false)
    // // see line 116 to see how to define a path
    // chassis.follow(example_txt, 15, 15000,true);
    // // wait until the chassis has traveled 10 inches. Otherwise the code directly after
    // // the movement will run immediately
    // // Unless its another movement, in which case it will wait
    // chassis.waitUntil(10);
    // pros::lcd::print(4, "Traveled 10 inches during pure pursuit!");
    // // wait until the movement is done
    // chassis.waitUntilDone();
    // pros::lcd::print(4, "pure pursuit finished!");
}


/**
 * Runs in driver control
 */
void opcontrol() {

    // pros::Task screenTask([&]() {
    //     while (true) {
    //         // print robot location to the brain screen
    //         pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
    //         pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
    //         // pros::lcd::print(2, "Theta: %f", (encoder.get_value()  1e10)); // heading
    //         // pros::lcd::print(2, "Theta: %i", encoder.get_value()); // heading
    //         // log position telemetry
    //         // lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
    //         // delay to save resources
    //         pros::delay(50);
    //     }
    // });
    // controller
    // loop to continuously update motors

    while (true) {

        // CLAMP
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
        //     clampToggle();
        // }

        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        //     doinkerToggle();
        // }

        // // INTAKE
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        //     setIntake(1, true);
        // }

        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        //     setIntake(-1, true);
        // }

        // if(hue > 210 && hue < 270 && TEAM_COLOR == "RED") {
        // double hue = optical.get_hue();
        // if(hue > 210 && hue < 270) {
        //   // blue
        //   pros::lcd::print(4, "BLUE"); // x
          
        //   pros::Task screenTask(ringThrower);
        // } else if (hue < 15 || hue > 345) {
        //   // red
        //   pros::Task screenTask(ringThrower);
        //   pros::lcd::print(4, "RED");
        // }
        // pros::lcd::print(3, "%f", optical.get_hue()); // x
        // pros::lcd::print(4, "%i", optical.get_proximity()); // x

        // LADY BROWN

        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN )) {
        //     unarmLadyBrown();
        // }
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT )) {
        //     armLadyBrown();
        // }
        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP )) {
        //     scoreLadyBrown();
        // }

        // if(controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1 )) {
        //   pros::Task screenTask(slammer);
        // }


        // if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1 )) {
        //   pros::lcd::print(2, "R1"); // x
        //     freeRotation = true;
        //     lady_brown.move(100); 
        // } else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2 )) {
        //   pros::lcd::print(2, "R2"); // x
        //     freeRotation = true;
        //     lady_brown.move(-100); 
        // } 
        // else if (freeRotation) {
        //     lady_brown.move(0); 
        // }


        // get joystick positions
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // move the chassis with curvature drive
        chassis.arcade(leftY, rightX);
        // delay to save resources
        pros::delay(10);
    }
}