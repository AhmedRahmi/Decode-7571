package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTransfer;


@Autonomous
public class FarAutoBasicBlue extends BreadAutonomous {

    @Override
    public void runOpMode() {

        setup();

        AutoActions.setBreadBot(this.bread);


        ElapsedTime timer = new ElapsedTime();


        Pose2d pose = new Pose2d(
                BreadConstants.TILE_LEN * 2 - BreadConstants.BOT_LENGTH*0.5 + 2,
                BreadConstants.TILE_LEN * 3 - 9 - BreadConstants.BOT_WIDTH*0.5,
                Math.PI
        );

        this.bread.drive.drive = new MecanumDrive(
                hardwareMap,
                pose
        );


        bread.transfer.closeGate();
        bread.transfer.stop();

        MecanumDrive drive = this.bread.drive.drive;

        Action spinUp = new AutoActions.SpinUpShooterAction();

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(new Pose2d(
                                BreadConstants.TILE_LEN * 0.5,
                                BreadConstants.TILE_LEN * 0.5,
                                -Math.PI * 3/4
                        ), -Math.PI * 3/4)
                        .build()
        );

        Action firePreload = new SequentialAction(
                new AutoActions.ShootAction(),
                new AutoActions.ShootAction(),
                new AutoActions.ShootAction()
        );

        Action determinePreload = new SequentialAction(
                drive.actionBuilder(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5,
                        BreadConstants.TILE_LEN * 0.5,
                        -Math.PI/4
                ))
                        .turnTo(Math.PI/8)
                        .build(),
                new AutoActions.DetectPattern()
        );


        waitForStart();

        Actions.runBlocking(new SequentialAction(
                new ParallelAction(spinUp,driveToShoot),
                firePreload
        ));




    }
}
