package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.dashboard.config.Config;
/**
 * @brief Contains all constant values required for Bread functionality.  All bot characteristics and settings should be here.
 *
 * Generally speaking, configurable constants should only be in here, and should only be used in classes in the abe package.
 */
// make configurable from dashboard
@Config
public class BreadConstants {


    // general... //

    public static double DETECTION_DISTANCE = 3;

    // drive related... //
    // @TODO: not updated for new season
    public static double IMU_P = 1.1;
    public static double IMU_I = 0.05;
    public static double IMU_D = 0.12;

    public static double BOT_LENGTH = 17.1; // 17 inches
    public static double BOT_WIDTH = 14;
    public static double TILE_LEN = 24;

    // drive / teleop pid related //


    public static double KP_FORWARD_VEL = 1.45;
    public static double KP_LATERAL_VEL = 1.5;
    public static double KP_ANGULAR_VEL = 1.3;
    public static double KP_ANGULAR_POS = 4.5;
    public static double KD_ANGULAR_POS = 0.0;


    public static double MIN_TURN_TOWARDS_SPEED = 0.15;
    public static double MAX_FORWARD_VEL = 125; // inches/sec, just a guess
    public static double MAX_LATERAL_VEL = 125; // should be same as forward bcs its one of the field axis
    public static double MAX_ANGULAR_VEL = Math.PI * 2; // we using radians/sec IG


    public static double MAX_FORWARD_ACC = 250;
    public static double MAX_LATERAL_ACC = 250;
    public static double MAX_ANGULAR_ACC = Math.PI * 5;

    public static double MAX_FORWARD_DEC = -200;
    public static double MAX_LATERAL_DEC = -200;
    public static double MAX_ANGULAR_DEC = -Math.PI * 5;


    public static double MAX_FORWARD_JERK = MAX_FORWARD_VEL * 21;
    public static double MAX_LATERAL_JERK = MAX_LATERAL_VEL * 21;
    public static double MAX_ANGULAR_JERK = MAX_ANGULAR_VEL * 21;

    public static double FORWARD_TAU = 0.07;
    public static double LATERAL_TAU = 0.07;
    public static double ANGULAR_TAU = 0.07;

    // intake related //

    public static double INTAKE_GEAR_RATIO = 1;
    public static double INTAKE_TPR = 145.1;

    // conveyor/transfer related //

    public static double CONVEYOR_GEAR_RATIO = 1;
    public static double CONVEYOR_TPR = 537.7;

    public static double MAX_TRANSFER_SPEED = 435.0/60.0;

    public static double CONVEYOR_SLOW = 0.6;


    // shooter
    public static double SHOOTER_GEAR_RATIO = 1;
    public static double SHOOTER_TPR = 28;
    public static double SHOOTER_VELOCITY = 5400.0 * 0.85 / 60; /*TODO make sure value for this works */


    // trigger related //

    public static double TRIGGER_OPEN = 0.0;
    public static double TRIGGER_CLOSE = 0.32;

    // camera related //

    public static double CAMERA_UP = 0;
    public static double CAMERA_DOWN = 0.5;



}