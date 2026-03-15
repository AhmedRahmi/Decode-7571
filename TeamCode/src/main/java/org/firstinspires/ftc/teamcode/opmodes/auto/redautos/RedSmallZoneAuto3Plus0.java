package org.firstinspires.ftc.teamcode.opmodes.auto.redautos;

import com.acmerobotics.roadrunner.Pose2dDual;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus0;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus3;

@Autonomous(name="RED | small zone 3+0", group="Small Zone Comp Red Autos", preselectTeleOp = "AdvancedDrive")
public class RedSmallZoneAuto3Plus0 extends SmallZoneAuto3Plus0 {
    @Override
    public void runOpMode() {
        BreadGlobal.setRedAlliance();
        runAuto(pose2dDual -> new Pose2dDual<>(pose2dDual.position.x, pose2dDual.position.y.unaryMinus(), pose2dDual.heading.inverse()));
    }
}
