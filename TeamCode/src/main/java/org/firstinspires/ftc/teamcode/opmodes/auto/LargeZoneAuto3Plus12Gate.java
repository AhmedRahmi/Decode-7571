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
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;

import java.util.Arrays;


public abstract class LargeZoneAuto3Plus12Gate extends BreadAutonomous {

    PoseMap poseTransform;

    Pose2d pose = new Pose2d(
            BreadConstants.TILE_LEN * 2 - BreadConstants.BOT_LENGTH*0.5,
            BreadConstants.TILE_LEN * 3 - 9 - BreadConstants.BOT_WIDTH*0.5,
            Math.PI
    );

    Pose2d shootPose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5-3,
            BreadConstants.TILE_LEN * 0.5,
            -Math.PI * 3/4
    );

    Pose2d line1Pose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5-2,
            BreadConstants.TILE_LEN+6.5,
            Math.PI/2
    );

    Pose2d line2Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 0.5-4,
            BreadConstants.TILE_LEN+6.5,
            Math.PI/2
    );

    Pose2d line3Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 1.5-2,
            BreadConstants.TILE_LEN+2,
            Math.PI/2
    );

    Pose2d gatePose = new Pose2d(
            -BreadConstants.TILE_LEN * 0.5-2.5,
            BreadConstants.TILE_LEN*2.5+4.5,
            Math.PI * 0.42
    );

    double intakePauseY = BreadConstants.TILE_LEN+7;
    double intakeEndY = BreadConstants.TILE_LEN * 2.0+6.7;


    public void runAuto(PoseMap poseTransform) {

        this.poseTransform = poseTransform;

        setup();

        AutoActions.setBreadBot(this.bread);


        ElapsedTime timer = new ElapsedTime();


        VelConstraint superSpeed = new MinVelConstraint(Arrays.asList(
                bread.drive.drive.kinematics.new WheelVelConstraint(65), // TIL
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)
        ));

        AccelConstraint superAccel = new ProfileAccelConstraint(-35, 90);



        this.bread.drive.drive.localizer.setPose(poseTransform.map(Pose2dDual.constant(pose,3)).value()); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;
        BreadGlobal.universalDrive = this.bread.drive.drive;

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose, poseTransform)
                        .setTangent(-Math.PI/2)
                        .strafeToSplineHeading(new Vector2d(pose.position.x-7, pose.position.y-10), shootPose.heading,superSpeed,superAccel)
//                        .setReversed(true)
                        .splineTo(shootPose.position, shootPose.heading.toDouble()+0.20, superSpeed, superAccel)
//                        .setReversed(false)
                        .build()
        );






        TrajectoryActionBuilder driveToFirstLine = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .strafeToSplineHeading(new Vector2d(shootPose.position.x - 4, shootPose.position.y), Math.PI, superSpeed, superAccel)
                .splineTo(line2Pose.position,Math.PI/2, superSpeed);

        Action getFirstLine = getLine(line2Pose, driveToFirstLine, 7.4);


        Action driveToShootFirstLine =
                drive.actionBuilder(new Pose2d(
                                line2Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ), poseTransform)
                        .setReversed(true)
                        .splineTo(new Vector2d(shootPose.position.x-15,shootPose.position.y+15), -Math.PI/4, superSpeed, superAccel)
//                        .splineTo(shootPose.position, shootPose.heading.minus(Rotation2d.exp(-Math.PI)), superSpeed, superAccel)
//                        .setReversed(false)
//                        .setTangent(-Math.PI/4)
                        .strafeToSplineHeading(shootPose.position, shootPose.heading, superSpeed, superAccel)
                        .build();


        Action driveToGate1 = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .strafeToSplineHeading(new Vector2d(shootPose.position.x-7, shootPose.position.y+9), Math.PI*5/8, superSpeed,superAccel)
                .splineTo(gatePose.position, gatePose.heading, superSpeed, new ProfileAccelConstraint(-40,70))
                .build();

        Action getFromGate1 = new SequentialAction(new ParallelAction(
                driveToGate1,
                new AutoActions.SpinUpIntakeAction(0.75)

        ),drive.new CorrectionAction(poseTransform.map(Pose2dDual.constant(gatePose,3)).value(), 50),new SleepAction(1));

        Action driveToShootGate1 = drive.actionBuilder(gatePose, poseTransform)
                .setReversed(true)
                .splineTo(new Vector2d(shootPose.position.x-15, shootPose.position.y+15), -Math.PI/4, superSpeed, superAccel)
                .strafeToSplineHeading(shootPose.position, shootPose.heading, superSpeed, superAccel)
                .build();

        Action driveToGate2 = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .strafeToSplineHeading(new Vector2d(shootPose.position.x-7, shootPose.position.y+9), Math.PI*5/8, superSpeed,superAccel)
                .splineTo(gatePose.position, gatePose.heading, superSpeed, new ProfileAccelConstraint(-40,70))
                .build();


        Action getFromGate2 = new SequentialAction(new ParallelAction(
                driveToGate2,

                new AutoActions.SpinUpIntakeAction(0.75)

        ),drive.new CorrectionAction(poseTransform.map(Pose2dDual.constant(gatePose,3)).value(),50),new SleepAction(1));

        Action driveToShootGate2 = drive.actionBuilder(gatePose, poseTransform)
                .setReversed(true)
                .splineTo(new Vector2d(shootPose.position.x-15, shootPose.position.y+15), -Math.PI/4, superSpeed, superAccel)
                .strafeToSplineHeading(shootPose.position, shootPose.heading, superSpeed, superAccel)
                .build();


        TrajectoryActionBuilder driveToSecondLine = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI/2)
                .splineToSplineHeading(line1Pose,Math.PI/2,superSpeed,superAccel);

        Action getSecondLine = getLine(line1Pose, driveToSecondLine,0);


        Action driveToShootSecondLine =
                drive.actionBuilder(new Pose2d(
                                line1Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ), poseTransform)
                        .setReversed(true)
                        .splineTo(new Vector2d(shootPose.position.x, shootPose.position.y+14), -Math.PI/2, superSpeed, superAccel)
                        .strafeToSplineHeading(shootPose.position, shootPose.heading, superSpeed, superAccel)
                        .build();


        Action gtfo = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(0)
                .lineToX(shootPose.position.x+15, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShoot),
                fireAll(1.5),
                getFirstLine,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootFirstLine),
                fireAll(1.5),
                getFromGate1,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootGate1),
                fireAll(1.5),
                getFromGate2,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootGate2),
                fireAll(1.5),
                getSecondLine,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootSecondLine),
                fireAll(1.5),
                new AutoActions.OpenGateAction(),
                new AutoActions.SpinUpIntakeAction(),
                new SleepAction(0.05),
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
                        new AutoActions.UpdateSubsystemsAction(drive.localizer)
                )
        );


    }

    public Action getLine(Pose2d pose, Action driveTo) {
        return new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(1), driveTo),
                bread.drive.drive.actionBuilder(pose, poseTransform)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(50))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(50))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action getLine(Pose2d pose, TrajectoryActionBuilder driveTo, double extraDist) {
        return new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(1),
                        driveTo.setTangent(Math.PI/2)
                                .lineToY(intakeEndY + extraDist)
                                .build()),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action correctShootingPosition () {
        return bread.drive.drive.new CorrectionAction(shootPose, 100);
    }


    public Action spinUp () {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.675 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );
    }

    public Action fireAll() {
        return new SequentialAction(
                new AutoActions.OpenGateAction(),
                new SleepAction(0.2),
                new AutoActions.ShootAllAction(1),
                new AutoActions.StopShooterAction(),
                new AutoActions.CloseGateAction()
        );
    }

    public Action openGate () {
        return new SequentialAction(
                new SleepAction(0.3),
                new AutoActions.OpenGateAction(),
                new SleepAction(0.2)
        );
    }

    public Action fireAll(double threshold) {
        return new SequentialAction(
                new AutoActions.ShootAllAction(1, threshold),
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
