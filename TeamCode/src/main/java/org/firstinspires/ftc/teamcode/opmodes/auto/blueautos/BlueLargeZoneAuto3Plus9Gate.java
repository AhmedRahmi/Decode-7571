package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus12Gate;
import org.firstinspires.ftc.teamcode.opmodes.auto.LargeZoneAuto3Plus9Gate;


@Autonomous(name="BLUE | large zone 3+9 gate", group="Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueLargeZoneAuto3Plus9Gate extends LargeZoneAuto3Plus9Gate {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
