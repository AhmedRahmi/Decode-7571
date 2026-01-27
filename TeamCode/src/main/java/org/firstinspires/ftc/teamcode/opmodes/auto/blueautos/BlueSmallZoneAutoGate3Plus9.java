package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus6;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAutoGate3Plus9;


@Autonomous(name="BLUE | small zone gate 3+9", group="Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueSmallZoneAutoGate3Plus9 extends SmallZoneAutoGate3Plus9 {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
