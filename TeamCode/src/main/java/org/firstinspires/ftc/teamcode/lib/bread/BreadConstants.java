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

    // drive related... //
    // @TODO: not updated for new season
    public static double IMU_P = 1.1;
    public static double IMU_I = 0.05;
    public static double IMU_D = 0.12;

    public static double BOT_LENGTH = 432 / 24.5; // 17 inches
    public static double BOT_WIDTH = 17.5;
    public static double TILE_LEN = 24;

    // drive / teleop pid related //
    public static double FORWARD_P = 1;
    public static double LATERAL_P = 1;
    public static double ANGULAR_P = 1;

    public static double MAX_FORWARD_VEL = 40; // inches/sec, just a guess
    public static double MAX_LATERAL_VEL = 40; // note should not be same in final because mecanum is less efficient strafing
    public static double MAX_ANGULAR_VEL = Math.PI; // we using radians/sec IG


    public static double MAX_FORWARD_ACC = 40;
    public static double MAX_LATERAL_ACC = 40;
    public static double MAX_ANGULAR_ACC = Math.PI;

    // intake related //

    public static double INTAKE_GEAR_RATIO = 1;
    public static double INTAKE_TPR = 145.1;

    // conveyor/transfer related //

    public static double CONVEYOR_GEAR_RATIO = 1;
    public static double CONVEYOR_TPR = 537.7;

    public static double CONVEYOR_SLOW = 0.35;


    // shooter
    public static double SHOOTER_GEAR_RATIO = 1;
    public static double SHOOTER_TPR = 28;
    public static double SHOOTER_VELOCITY = 5400.0 * 0.85 / 60; /*TODO make sure value for this works */


    // trigger related //

    public static double TRIGGER_OPEN = 0.0;
    public static double TRIGGER_CLOSE = 0.3;

    // camera related //

    public static double CAMERA_UP = 0;
    public static double CAMERA_DOWN = 0.5;



}