package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus0;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus3;

@Autonomous(name="BLUE | large zone 3+0", group="Large Zone Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueLargeZoneAuto3Plus0 extends LargeZoneAuto3Plus0 {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
