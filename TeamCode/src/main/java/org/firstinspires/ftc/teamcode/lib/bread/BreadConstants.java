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


    // intake related //

    public static double INTAKE_GEAR_RATIO = 1;
    public static double INTAKE_TPR = 145.1;

    // conveyor related //

    public static double CONVEYOR_GEAR_RATIO = 1;
    public static double CONVEYOR_TPR = 537.7;


    // shooter
    public static double SHOOTER_GEAR_RATIO = 1;
    public static double SHOOTER_TPR = 28;
    public static double SHOOTER_VELOCITY = 100; /*TODO get value for this */


    // trigger related //

    public static double TRIGGER_OPEN = 0.04;
    public static double TRIGGER_CLOSE = 0;

    // camera related //

    public static double CAMERA_UP = 0;
    public static double CAMERA_DOWN = 0.5;



}