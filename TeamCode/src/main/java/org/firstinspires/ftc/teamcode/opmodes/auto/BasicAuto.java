package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;


@Autonomous
public class BasicAuto extends BreadAutonomous {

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

        Action randomThing = drive.actionBuilder(new Pose2d(BreadConstants.TILE_LEN * -1.5,BreadConstants.TILE_LEN * -3 + BreadConstants.BOT_WIDTH * 0.5, 0))
                .setTangent(Math.toRadians(135))
                .splineToSplineHeading(new Pose2d(BreadConstants.TILE_LEN * -2.4, BreadConstants.TILE_LEN * -2.4 - 3, Math.toRadians(45)), Math.PI)
                .build();

        Action randomThingTwo = new SleepAction(1);


    }
}
