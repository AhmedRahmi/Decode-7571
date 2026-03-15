package org.firstinspires.ftc.teamcode.opmodes.auto.redautos;

import com.acmerobotics.roadrunner.Pose2dDual;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus9Gate;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAutoHumanPlayerZone;


@Autonomous(name="RED | small zone 3+9 HPZ", group="Small Zone Comp Red Autos", preselectTeleOp = "AdvancedDrive")
public class RedSmallZoneAutoHumanPlayerZone extends SmallZoneAutoHumanPlayerZone {
    @Override
    public void runOpMode() {
        BreadGlobal.setRedAlliance();
        runAuto(pose2dDual -> new Pose2dDual<>(pose2dDual.position.x, pose2dDual.position.y.unaryMinus(), pose2dDual.heading.inverse()));
    }
}
