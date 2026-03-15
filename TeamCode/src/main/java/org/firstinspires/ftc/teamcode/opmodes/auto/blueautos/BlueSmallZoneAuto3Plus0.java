package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus0;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus3;

@Autonomous(name="BLUE | small zone 3+0", group="Small Zone Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueSmallZoneAuto3Plus0 extends SmallZoneAuto3Plus0 {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
