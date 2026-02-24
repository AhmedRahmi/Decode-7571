package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.MecanumDrive;

public final class BreadGlobal {
    public static Pose2d startPose = new Pose2d(0,0,0);

    public static MecanumDrive universalDrive;

    public static Alliance alliance = Alliance.BLUE_ALLIANCE;

    public enum Alliance {
        RED_ALLIANCE,
        BLUE_ALLIANCE
    }

    public static void setBlueAlliance() {
        alliance = Alliance.BLUE_ALLIANCE;
        return;
    }

    public static void setRedAlliance() {
        alliance = Alliance.RED_ALLIANCE;
        return;
    }


    public static void setDrive (MecanumDrive drive) {
        universalDrive = drive;
    }
}
