package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;


@Autonomous
public class FarAutoBasic extends BreadAutonomous {

    @Override
    public void runOpMode() {

        setup();

        AutoActions.setBreadBot(this.bread);


        ElapsedTime timer = new ElapsedTime();

        this.bread.drive.drive = new MecanumDrive(
                hardwareMap,
                new Pose2d(
                        BreadConstants.TILE_LEN * -1.5,
                        BreadConstants.TILE_LEN * -3 + BreadConstants.BOT_WIDTH * 0.5,
                        0
                )
        );


        MecanumDrive drive = this.bread.drive.drive;




    }
}
