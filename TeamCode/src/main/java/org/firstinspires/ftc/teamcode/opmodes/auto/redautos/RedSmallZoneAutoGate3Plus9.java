package org.firstinspires.ftc.teamcode.opmodes.auto.redautos;

import com.acmerobotics.roadrunner.Pose2dDual;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus6;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAutoGate3Plus9;


@Autonomous(name="RED | small zone gate 3+9", group="Comp Red Autos", preselectTeleOp = "AdvancedDrive")
public class RedSmallZoneAutoGate3Plus9 extends SmallZoneAutoGate3Plus9 {
    @Override
    public void runOpMode() {
        BreadGlobal.setRedAlliance();
        runAuto(pose2dDual -> new Pose2dDual<>(pose2dDual.position.x, pose2dDual.position.y.unaryMinus(), pose2dDual.heading.inverse()));
    }
}
