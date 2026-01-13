package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseMap;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;

import java.util.Arrays;


public abstract class LargeZoneAuto3Plus9 extends BreadAutonomous {

    PoseMap poseTransform;

    Pose2d pose = new Pose2d(
            BreadConstants.TILE_LEN * 2 - BreadConstants.BOT_LENGTH*0.5 + 2,
            BreadConstants.TILE_LEN * 3 - 9 - BreadConstants.BOT_WIDTH*0.5,
            Math.PI
    );

    Pose2d shootPose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5 - 6,
            BreadConstants.TILE_LEN * 0.5,
            -Math.PI * 3/4 - 0.05
    );

    Pose2d line1Pose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5 - 5,
            BreadConstants.TILE_LEN+4,
            Math.PI/2
    );

    Pose2d line2Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 0.5 - 5,
            BreadConstants.TILE_LEN+4,
            Math.PI/2
    );

    Pose2d line3Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 1.5 - 7,
            BreadConstants.TILE_LEN+2,
            Math.PI/2
    );

    double intakePauseY = BreadConstants.TILE_LEN+5;
    double intakeEndY = BreadConstants.TILE_LEN * 2.0+6.7;


    public void runAuto(PoseMap poseTransform) {

        this.poseTransform = poseTransform;

        setup();

        AutoActions.setBreadBot(this.bread);


        ElapsedTime timer = new ElapsedTime();


        VelConstraint superSpeed = new MinVelConstraint(Arrays.asList(
                bread.drive.drive.kinematics.new WheelVelConstraint(70), // TIL
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)
        ));

        AccelConstraint superAccel = new ProfileAccelConstraint(-50, 70);


        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            line1Pose = new Pose2d(line1Pose.position.x + 2, line1Pose.position.y, line1Pose.heading.toDouble());
        }

        if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            line1Pose = new Pose2d(line1Pose.position.x - 3.0, line1Pose.position.y, line1Pose.heading.toDouble());
        }

        if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            line2Pose = new Pose2d(line2Pose.position.x - 3.0, line2Pose.position.y, line2Pose.heading.toDouble());
        }

        if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            shootPose = new Pose2d(shootPose.position.x + 1.0, shootPose.position.y - 1.0, shootPose.heading.toDouble());
        }


        this.bread.drive.drive.localizer.setPose(poseTransform.map(Pose2dDual.constant(pose,3)).value()); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose, poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(new Pose2d(shootPose.position.x + 1, shootPose.position.y - 1, shootPose.heading.toDouble()), -Math.PI * 3/4, superSpeed, superAccel)
                        .build()
        );



        Action determinePattern = new SequentialAction(
                drive.actionBuilder(shootPose, poseTransform)
                        .turnTo(Math.PI * 7/8)
                        .build(),
                new AutoActions.DetectPattern()
        );

        Action driveToFirstLine = drive.actionBuilder(new Pose2d(shootPose.position,
                        Math.PI * 7/8), poseTransform)
                .setTangent(Math.PI/2)
                .splineToSplineHeading(line1Pose,Math.PI/2, superSpeed, superAccel)
                .build();

        Action getFirstLine = getLine(line1Pose, driveToFirstLine);


        Pose2d shootPoseFirst = shootPose;

        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            shootPoseFirst = new Pose2d(shootPose.position.x + 1.5, shootPose.position.y - 1.5, shootPose.heading.toDouble());
        }

        Action driveToShootFirstLine =
                drive.actionBuilder(new Pose2d(
                        line1Pose.position.x,
                        intakeEndY,
                        Math.PI/2
                ), poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPoseFirst, -Math.PI/2, superSpeed, superAccel)
                        .build();



        Action driveToSecondLine = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .splineToSplineHeading(line2Pose,Math.PI/2, superSpeed, superAccel)
                .build();

        Action getSecondLine = getLine(line2Pose, driveToSecondLine, 6);


        Pose2d shootPoseSecond = shootPose;

        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            shootPoseSecond = new Pose2d(shootPose.position.x + 3, shootPose.position.y - 3, shootPose.heading.toDouble());
        }

        Action driveToShootSecondLine =
                drive.actionBuilder(new Pose2d(
                                line2Pose.position.x,
                                intakeEndY+6,
                                Math.PI/2
                        ), poseTransform)
                        .setTangent(-Math.PI/4)
                        .splineToSplineHeading(shootPoseSecond, -Math.PI/4, superSpeed, superAccel)
                        .build();

        Action driveToThirdLine = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .splineToSplineHeading(line3Pose,Math.PI/2, superSpeed, superAccel)
                .build();

        Action getThirdLine = getLine(line3Pose, driveToThirdLine, 6);


        Pose2d shootPoseThird = shootPose;

        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            shootPoseSecond = new Pose2d(shootPose.position.x + 3, shootPose.position.y - 3, shootPose.heading.toDouble());
        }

        Action driveToShootThirdLine =
                drive.actionBuilder(new Pose2d(
                                line3Pose.position.x,
                                intakeEndY+6,
                                Math.PI/2
                        ), poseTransform)
                        .setTangent(-Math.PI/4)
                        .splineToSplineHeading(shootPoseThird, -Math.PI/4, superSpeed, superAccel)
                        .build();


        Action gtfo = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .lineToY(shootPose.position.y+10, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), backBallsUp(), driveToShoot, openGate()),
                fireAll(),
                determinePattern,
                getFirstLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootFirstLine, openGate()),
                fireAll(),
                getSecondLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootSecondLine, openGate()),
                fireAll(),
                getThirdLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootThirdLine, openGate()),
                fireAll(),
                new AutoActions.OpenGateAction(),
                new AutoActions.SpinUpIntakeAction(),
                gtfo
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

        drive.updatePoseEstimate();
        BreadGlobal.startPose = drive.localizer.getPose();

    }

    public Action openGate () {
        return new AutoActions.OpenGateAction();
    }

    public Action getLine(Pose2d pose, Action driveTo) {
        return new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(0.15), driveTo),
                bread.drive.drive.actionBuilder(pose, poseTransform)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(35))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(35))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action getLine(Pose2d pose, Action driveTo, double extraDist) {
        return new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(0.15), driveTo),
                bread.drive.drive.actionBuilder(pose, poseTransform)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(35))))
                        .lineToY(intakeEndY + extraDist, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(35))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action correctShootingPosition () {
        return bread.drive.drive.new CorrectionAction(shootPose, 100);
    }


    public Action spinUp () {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.718 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );
    }

    public Action fireAll() {
        return new SequentialAction(
                new AutoActions.ShootAllAction(1),
                new AutoActions.StopShooterAction(),
                new AutoActions.CloseGateAction()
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
