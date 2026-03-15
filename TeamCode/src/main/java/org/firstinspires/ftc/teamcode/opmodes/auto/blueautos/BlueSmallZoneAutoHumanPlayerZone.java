package org.firstinspires.ftc.teamcode.opmodes.auto.blueautos;

import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAuto3Plus9Gate;
import org.firstinspires.ftc.teamcode.opmodes.auto.SmallZoneAutoHumanPlayerZone;


@Autonomous(name="BLUE | small zone 3+9 HPZ", group="Small Zone Comp Blue Autos", preselectTeleOp = "AdvancedDrive")
public class BlueSmallZoneAutoHumanPlayerZone extends SmallZoneAutoHumanPlayerZone {
    @Override
    public void runOpMode() {
        BreadGlobal.setBlueAlliance();
        runAuto(new IdentityPoseMap());
    }
}
