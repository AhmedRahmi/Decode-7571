package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TankKinematics;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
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



        VelConstraint superSpeed = new MinVelConstraint(Arrays.asList(
                bread.drive.drive.kinematics.new WheelVelConstraint(70), // TIL
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)
        ));

        AccelConstraint superAccel = new ProfileAccelConstraint(-50, 70);


        Pose2d pose = new Pose2d(
                BreadConstants.TILE_LEN * 2 - BreadConstants.BOT_LENGTH*0.5 + 2,
                BreadConstants.TILE_LEN * 3 - 9 - BreadConstants.BOT_WIDTH*0.5,
                Math.PI
        );

        Pose2d shootPose = new Pose2d(
                BreadConstants.TILE_LEN * 0.5 - 4,
                BreadConstants.TILE_LEN * 0.5,
                -Math.PI * 3/4
        );

        Pose2d line1Pose = new Pose2d(
                BreadConstants.TILE_LEN * 0.5 - 6,
                BreadConstants.TILE_LEN+2,
                Math.PI/2
        );

        Pose2d line2Pose = new Pose2d(
                -BreadConstants.TILE_LEN * 0.5 - 6,
                BreadConstants.TILE_LEN+2,
                Math.PI/2
        );

        Pose2d line3Pose = new Pose2d(
                -BreadConstants.TILE_LEN * 1.5 - 6,
                BreadConstants.TILE_LEN+2,
                Math.PI/2
        );

        double intakePauseY = BreadConstants.TILE_LEN+5;
        double intakeEndY = BreadConstants.TILE_LEN * 2.0+2;

        this.bread.drive.drive.localizer.setPose(pose); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI * 3/4, superSpeed, superAccel)
                        .build()
        );



        Action determinePattern = new SequentialAction(
                drive.actionBuilder(shootPose)
                        .turnTo(Math.PI * 7/8)
                        .build(),
                new AutoActions.DetectPattern()
        );

        Action driveToFirstLine = drive.actionBuilder(new Pose2d(shootPose.position,
                        Math.PI * 7/8))
                .setTangent(Math.PI/2)
                .splineToSplineHeading(line1Pose,Math.PI/2)
                .build();

        Action getFirstLine = new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(), driveToFirstLine),
                drive.actionBuilder(line1Pose)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(9))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(9))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );




        Action driveToShootFirstLine =
                drive.actionBuilder(new Pose2d(
                        line1Pose.position.x,
                        intakeEndY,
                        Math.PI/2
                ))
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI/2, superSpeed, superAccel)
                        .build();



        Action driveToSecondLine = drive.actionBuilder(new Pose2d(shootPose.position,
                        Math.PI * 7/8))
                .setTangent(Math.PI/2)
                .splineToSplineHeading(line2Pose,Math.PI/2)
                .build();

        Action getSecondLine = new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(), driveToSecondLine),
                drive.actionBuilder(line2Pose)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(7))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(7))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );

        Action driveToShootSecondLine =
                drive.actionBuilder(new Pose2d(
                                line2Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ))
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI/2, superSpeed, superAccel)
                        .build();




        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), backBallsUp(), driveToShoot),
                fireAll(),
                determinePattern,
                getFirstLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootFirstLine),
                fireAll(),
                getSecondLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootSecondLine),
                fireAll()
        );
//
//        Action fullAuto = new SequentialAction(
//                spinUp(),
//                fireAll()
//        );



        waitForStart();

        Actions.runBlocking(
                new ParallelAction(
                        fullAuto,
                        new AutoActions.UpdateSubsystemsAction()
                )
        );
    }


    public Action spinUp () {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.725 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );
    }

    public Action fireAll() {
        return new SequentialAction(
                new AutoActions.OpenGateAction(),
                new SleepAction(0.3),
                new AutoActions.ShootAllAction(1),
                new AutoActions.StopShooterAction(),
                new AutoActions.CloseGateAction(),
                new SleepAction(0.3)
        );
    }

    public Action backBallsUp () {
        return new SequentialAction(
                new AutoActions.BackTransferAction(),
                new SleepAction(0.5),
                new AutoActions.StopTransferAction(),
                new AutoActions.StopIntakeAction()
//                new SleepAction(0.1)
        );
    }
}
