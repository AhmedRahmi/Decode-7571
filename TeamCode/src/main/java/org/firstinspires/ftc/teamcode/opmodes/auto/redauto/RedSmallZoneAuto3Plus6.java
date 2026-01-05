package org.firstinspires.ftc.teamcode.opmodes.auto.redauto;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus6;


@Autonomous(name="RED | small zone 3+6", group="Comp Autos", preselectTeleOp = "AdvancedDrive")
public class RedSmallZoneAuto3Plus6 extends SmallZoneAuto3Plus6 {
    @Override
    public void runOpMode() {
        BreadGlobal.setRedAlliance();
        runAuto(pose2dDual -> new Pose2dDual<>(pose2dDual.position.x, pose2dDual.position.y.unaryMinus(), pose2dDual.heading.inverse()));
    }
}
