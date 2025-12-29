package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;

import java.util.Arrays;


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

        this.bread.drive.drive.localizer.setPose(pose); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;

        Action spinUp = new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.70 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(new Pose2d(
                                BreadConstants.TILE_LEN * 0.5 - 4,
                                BreadConstants.TILE_LEN * 0.5,
                                -Math.PI * 3/4
                        ), -Math.PI * 3/4)
                        .build()
        );

        Action firePreload = new SequentialAction(
                new AutoActions.OpenGateAction(),
                new SleepAction(0.3),
                new AutoActions.ShootAction(false, 1),
                new SleepAction(0.1),
                new AutoActions.ShootAction(false, 2),
                new SleepAction(0.1),
                new AutoActions.ShootAction(true, 3),
                new AutoActions.StopShooterAction()
        );

        Action determinePattern = new SequentialAction(
                drive.actionBuilder(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5 - 4,
                        BreadConstants.TILE_LEN * 0.5,
                        -Math.PI * 3/4
                ))
                        .turnTo(Math.PI * 7/8)
                        .build(),
                new AutoActions.DetectPattern()
        );

        Action driveToExtraBalls = drive.actionBuilder(new Pose2d(BreadConstants.TILE_LEN * 0.5,
                        BreadConstants.TILE_LEN * 0.5 - 4,
                        Math.PI * 7/8))
                .setTangent(Math.PI/2)
                .splineToSplineHeading(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5 - 8,
                        BreadConstants.TILE_LEN * 1.0,
                        Math.PI/2
                ),Math.PI/2)
                .build();

        Action getExtraBalls = new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(), driveToExtraBalls),
                drive.actionBuilder(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5 - 8,
                        BreadConstants.TILE_LEN * 1.0,
                        Math.PI/2
                ))      .setTangent(Math.PI/2)
                        .lineToY(BreadConstants.TILE_LEN * 2.0+5, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(10))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );


        Action backBallsUp = new SequentialAction(
                new AutoActions.BackTransferAction(),
                new SleepAction(0.5),
                new AutoActions.StopTransferAction(),
                new AutoActions.StopIntakeAction()
//                new SleepAction(0.1)
        );



        Action driveToShootPattern =
                drive.actionBuilder(new Pose2d(
                        BreadConstants.TILE_LEN * 0.5 - 8,
                        BreadConstants.TILE_LEN * 2.0 + 5,
                        Math.PI/2
                ))
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(new Pose2d(
                                BreadConstants.TILE_LEN * 0.5 - 4,
                                BreadConstants.TILE_LEN * 0.5,
                                -Math.PI * 3/4
                        ), -Math.PI/2)
                        .build();

        Action spinUpAgain = new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.70 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );

        Action firePattern =  new SequentialAction(
                new AutoActions.OpenGateAction(),
                new SleepAction(0.3),
                new AutoActions.ShootAction(false, 4),
                new SleepAction(0.1),
                new AutoActions.ShootAction(false, 5),
                new SleepAction(0.1),
                new AutoActions.ShootAction(true,6),
                new AutoActions.StopShooterAction()
        );

//        Action fullAuto = new SequentialAction(
//                new ParallelAction(spinUp, driveToShoot),
//                firePreload,
//                determinePattern,
//                getExtraBalls,
//                new ParallelAction(spinUpAgain, backBallsUp, driveToShootPattern),
//                firePattern
//        );

        Action fullAuto = new SequentialAction(
                spinUp,
                firePreload
        );



        waitForStart();

        Actions.runBlocking(
                new ParallelAction(
                        fullAuto,
                        new AutoActions.UpdateSubsystemsAction()
                )
        );






    }
}
