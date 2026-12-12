/*
Copyright 2026 FIRST Tech Challenge Team 6996

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction,
including without limitation the rights to use, copy, modify, merge, publish, distribute,
sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT
NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.text.SimpleDateFormat;
import java.util.Date;

/**
 * This file contains a minimal example of an iterative (Non-Linear) "OpMode". An OpMode is a
 * 'program' that runs in either the autonomous or the TeleOp period of an FTC match. The names
 * of OpModes appear on the menu of the FTC Driver Station. When an selection is made from the
 * menu, the corresponding OpMode class is instantiated on the Robot Controller and executed.
 *
 * Remove the @Disabled annotation on the next line or two (if present) to add this OpMode to the
 * Driver Station OpMode list, or add a @Disabled annotation to prevent this OpMode from being
 * added to the Driver Station.
 */
@Autonomous

public class Auto3 extends OpMode {
    /* Declare OpMode members. */
    MyRobot robot;
    private final int STATE_WAITING = 0;
    private final int STATE_SHOOTING = 1;
    private final int STATE_DRIVE_FORWARD = 2;
    private final int STATE_ROTATE = 3;
    private final int STATE_FLOWER = 444;
    private final int STATE_INTAKE = 4;
    private final int STATE_SHOOTING_2 = 5;
    private final int STATE_DRIVE_BACKWARD_2 = 6;
    private final int STATE_DRIVE_FORWARD_2 = 7;
    private final int STATE_ROTATE_2 = 8;
    private final int STATE_DRIVE_FORWARD_3 = 9;
    private final int STATE_DRIVE_BACKWARD = 10;
    private final int STATE_ROTATE_3 = 11;
    private final int STATE_ROTATE_4 = 12;
    private final int STATE_DRIVE_FORWARD_4 = 13;
    private final int STATE_DONE = 99;
    private int current_state = STATE_WAITING;
    private boolean isStateInitialized = false;
    ElapsedTime timer = new ElapsedTime();
    

    @Override
    public void init() {
        robot = new MyRobot();
        robot.init(hardwareMap);
        telemetry.addData("Status", "Initialized");

    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit PLAY
     */
    @Override
    public void init_loop() {
        timer.reset();
        if (gamepad1.xWasPressed()) {
            robot.setAlliance(Constants.kALLIANCE_BLUE);
        }
        else if (gamepad1.bWasPressed()) {
            robot.setAlliance(Constants.kALLIANCE_RED);
        }
        telemetryAlliance();
    }

    /*
     * Code to run ONCE when the driver hits PLAY
     */
    @Override
    public void start() {
        timer.reset();
        timer.startTime();
        current_state = STATE_WAITING;
        robot.resetYaw();
        robot.resetMotorPosition();
        robot.setFlowerUp();
    }

    /*
     * Code to run REPEATEDLY after the driver hits PLAY but before they hit STOP
     */
    @Override
    public void loop() {
        telemetry.addData("Current State:", current_state);
        telemetry.addData("Launch State:", robot.getLaunchStateName());
        telemetry.addData("Motors Target", "left (%d), right (%d)", 
        robot.leftDrive.getTargetPosition(), 
        robot.rightDrive.getTargetPosition());
        telemetry.addData("Motors Current", "left (%d), right (%d)", 
        robot.leftDrive.getCurrentPosition(), 
        robot.rightDrive.getCurrentPosition());       
        switch (current_state) {
            case STATE_WAITING: {
                if (timer.seconds() > 1) {
                    current_state = STATE_SHOOTING;
                    timer.reset();
                }
                break;
            }
            case STATE_SHOOTING: {
                if (!isStateInitialized) {
                    robot.startLaunch();
                    isStateInitialized = true;
                }
                robot.launch();
                if (robot.getLaunchState() == 3) {
                    current_state = STATE_DRIVE_FORWARD; // robot is actually facing the other way
                    isStateInitialized = false;
                    robot.stopMotors();
                }
                break;
            }
            case STATE_DRIVE_FORWARD: {
                if (robot.drive(0.5, 2499, DistanceUnit.MM, 2)) {
                    current_state = STATE_ROTATE;
                }
                break;
            }
            case STATE_ROTATE: {
                
                if (!isStateInitialized) {
                    // Target a 90-degree turn relative to current orientation
                    robot.setupTurnTargets(90);
                    isStateInitialized = true;
                }

                // Execute rotation, check heading error tolerance
                if (robot.hasReachedTargetAngle()) {
                    robot.stopMotors();
                    current_state = STATE_DRIVE_FORWARD_2;
                    robot.setFlowerDown();
                    isStateInitialized = false;
                    //robot.runUsingEncoders();
                    robot.resetMotorPosition();
                }
                break;
            } 
            case STATE_SHOOTING_2: {
                if (!isStateInitialized) {
                    robot.intake(1);
                    robot.startLaunchForce();
                    isStateInitialized = true;
                }
                robot.launch();
                if (robot.getLaunchState() == 3) {
                    current_state = STATE_DRIVE_BACKWARD_2; //STATE_ROTATE_4
                    isStateInitialized = false;
                    robot.resetMotorPosition();
                }
                break;
            }
            case STATE_DRIVE_BACKWARD_2: {
                if (robot.drive(0.5, 49, DistanceUnit.MM, 2)) {
                    current_state = STATE_ROTATE_4;
                }
                break;
            }
            case STATE_DRIVE_FORWARD_2: {
                //274
                if (robot.drive(0.5, 225, DistanceUnit.MM, 2)) {
                    current_state = STATE_ROTATE_2;
                }
                break;
            }
            case STATE_ROTATE_2: {
                if (!isStateInitialized) {
                    // Target a 90-degree turn relative to current orientation
                    robot.setupTurnTargets(90); //facing flower
                    isStateInitialized = true;
                }

                // Execute rotation, check heading error tolerance
                if (robot.hasReachedTargetAngle()) {
                    robot.stopMotors();
                    robot.intake(1);
                    current_state = STATE_DRIVE_FORWARD_3;
                    isStateInitialized = false;
                    //robot.runUsingEncoders();
                    robot.resetMotorPosition();
                }
                break;
            }
            case STATE_DRIVE_FORWARD_3: { //driving into the flower
                if (robot.drive(0.25, -509, DistanceUnit.MM, 2)) { //-2000
                    robot.stopMotors();
                    current_state = STATE_DRIVE_BACKWARD; //STATE_SHOOTING_2;
                    robot.resetMotorPosition();
                    isStateInitialized = false;
                }
                break;
            }
            case STATE_DRIVE_BACKWARD: { //towards the hive
                if (robot.drive(0.5, 79, DistanceUnit.MM, 1)) { //-2000
                    current_state = STATE_ROTATE_3;
                    isStateInitialized = false;
                }
                break;
            }
            case STATE_ROTATE_3: { // facing parking space
                if (!isStateInitialized) {
                    // Target a 15-degree turn relative to current orientation
                    robot.setupTurnTargets(15); //90;
                    isStateInitialized = true;
                }

                // Execute rotation, check heading error tolerance
                if (robot.hasReachedTargetAngle()) {
                    robot.stopMotors();
                    robot.intake(1);
                    current_state = STATE_SHOOTING_2; //STATE_DRIVE_FORWARD_4;
                    isStateInitialized = false;
                    //robot.runUsingEncoders();
                    robot.resetMotorPosition();
                }
                break;
            }
            case STATE_ROTATE_4: { //rotate after shooting to face park
                if (!isStateInitialized) {
                    // Target a 75-degree turn relative to current orientation
                    robot.setupTurnTargets(75);
                    isStateInitialized = true;
                }

                // Execute rotation, check heading error tolerance
                if (robot.hasReachedTargetAngle()) {
                    robot.stopMotors();
                    robot.intake(1);
                    current_state = STATE_DRIVE_FORWARD_4;
                    isStateInitialized = false;
                    //robot.runUsingEncoders();
                    robot.resetMotorPosition();
                }
                break;
            }
            case STATE_DRIVE_FORWARD_4: { // go to park
                if (robot.drive(0.5, -689, DistanceUnit.MM, 2)) { 
                    current_state = STATE_DONE;
                    isStateInitialized = false;
                }
                break;
            }
            case STATE_DONE: {
                robot.stopMotors();
                break;
            }
        }
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        // Do nothing
    }
    public void telemetryAlliance() {
        if (robot.team_alliance == Constants.kALLIANCE_BLUE) {
            telemetry.addData("Alliance:", "Blue");    
        }
        else if (robot.team_alliance == Constants.kALLIANCE_RED) {
            telemetry.addData("Alliance:", "Red");    
        }
    }
}
