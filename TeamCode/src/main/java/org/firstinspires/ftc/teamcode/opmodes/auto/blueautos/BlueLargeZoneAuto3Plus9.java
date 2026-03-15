package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus6;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus9;


@Autonomous(name="BLUE | large zone 3+9", group="Large Zone Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueLargeZoneAuto3Plus9 extends LargeZoneAuto3Plus9 {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
