package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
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

        Action spinUp = new AutoActions.SpinUpShooterAction(0.7 * BreadConstants.SHOOTER_VELOCITY);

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
                new SleepAction(0.1),
                new AutoActions.ShootAction(),
                new SleepAction(0.1),
                new AutoActions.ShootAction(),
                new AutoActions.StopShooterAction()
        );

        Action determinePattern = new SequentialAction(
                drive.actionBuilder(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5,
                        BreadConstants.TILE_LEN * 0.5,
                        -Math.PI * 3/4
                ))
                        .turnTo(Math.PI * 7/8)
                        .build(),
                new AutoActions.DetectPattern()
        );

        Action driveToExtraBalls = drive.actionBuilder(new Pose2d(BreadConstants.TILE_LEN * 0.5,
                        BreadConstants.TILE_LEN * 0.5,
                        Math.PI * 7/8))
                .setTangent(Math.PI/2)
                .splineToSplineHeading(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5,
                        BreadConstants.TILE_LEN * 1.0,
                        Math.PI/2
                ),Math.PI/2)
                .build();

        Action getExtraBalls = new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(), driveToExtraBalls)

        );


        waitForStart();

        Actions.runBlocking(new SequentialAction(
                new ParallelAction(spinUp,driveToShoot),
                firePreload,
                determinePattern,
                getExtraBalls
        ));




    }
}
