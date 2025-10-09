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
    // angle adjuster related... //

    public static double ANG_RPM = 117;
    public static double ANG_TPR = 1425.1;
    public static double ANG_GEAR_RATIO = 0.71428571428;
    public static double ANG_INIT_ANG_DEG = 45;
    public static double ANG_SPOOL_RADIUS = 0.71725;
    public static double ANG_MAX_VEL_ROT = ANG_RPM / 60;

    // slides related... //

    public static double SLI_RPM = 312;
    public static double SLI_TPR = 537.7;
    public static double SLI_GEAR_RATIO = 1;
    public static double SLI_MAX_EXT_TALL_IN = 27;
    public static double SLI_MAX_EXT_HOR_DEF_IN = 12.5;
    public static double SLI_SPOOL_RADIUS = 0.7519685;
    public static double SLI_MAX_VEL_ROT = SLI_RPM / 60;

    // AA IK related

    public static double AA_TOP_HEIGHT = 7.677;
    public static double AA_AXLE_OFFSET = 2.205;
    public static double AA_HOOK_X = 6.970;
    public static double AA_HOOK_Y = 0.846;

    public static final double AA_HOOK_DIST = Math.hypot(AA_HOOK_X, AA_HOOK_Y);
    public static final double AA_HOOK_ANGLE = Math.atan2(AA_HOOK_Y, AA_HOOK_X);

    // 1st DOF related... //

    public static double WRIST_STRAIGHT = 0.30;
    public static double WRIST_WALL = 0.425;
    public static double WRIST_PICK = 0;
    public static double WRIST_BACK = 0.65;
    public static double WRIST_SPECI = 0.6;

    // 2nd DOF related... //
    public static double SPIN_STRAIGHT = 0.5;
    public static double SPIN_PERPENDICULAR = 0.15;
    public static double SPIN_OTHER_PERPENDICULAR = 0.85;

    // 3rd DOF related... //
    public static double CLAW_CLOSED = 0.02;
    public static double CLAW_OPEN = 0.15;

    // hang related... //



}