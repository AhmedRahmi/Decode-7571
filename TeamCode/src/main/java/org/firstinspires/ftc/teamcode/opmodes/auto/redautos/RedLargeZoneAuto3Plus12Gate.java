package org.firstinspires.ftc.teamcode.opmodes.auto.redautos;

import com.acmerobotics.roadrunner.Pose2dDual;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus12Gate;


@Autonomous(name="RED | large zone 3+12 gate", group="Large Zone Comp Red Autos", preselectTeleOp = "AdvancedDrive")
public class RedLargeZoneAuto3Plus12Gate extends LargeZoneAuto3Plus12Gate {
    @Override
    public void runOpMode() {
        BreadGlobal.setRedAlliance();
        runAuto(pose2dDual -> new Pose2dDual<>(pose2dDual.position.x, pose2dDual.position.y.unaryMinus(), pose2dDual.heading.inverse()));
    }
}
