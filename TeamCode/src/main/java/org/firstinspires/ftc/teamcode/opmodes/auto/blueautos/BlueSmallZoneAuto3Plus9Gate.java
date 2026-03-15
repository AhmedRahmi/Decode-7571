package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus9Gate;


@Autonomous(name="BLUE | small zone 3+9 gate", group="Small Zone Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueSmallZoneAuto3Plus9Gate extends SmallZoneAuto3Plus9Gate {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
