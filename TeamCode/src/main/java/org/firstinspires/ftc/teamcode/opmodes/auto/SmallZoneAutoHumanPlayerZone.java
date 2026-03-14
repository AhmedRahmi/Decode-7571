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


public abstract class SmallZoneAutoHumanPlayerZone extends BreadAutonomous {


    PoseMap poseTransform;

    Pose2d pose = new Pose2d(
            -BreadConstants.TILE_LEN * 3 + BreadConstants.BOT_LENGTH*0.5,
            BreadConstants.TILE_LEN - BreadConstants.BOT_WIDTH*0.5,
            Math.PI
    );
    Vector2d shootLocation = new Vector2d(
            -BreadConstants.TILE_LEN * 2-6.5,
            BreadConstants.TILE_LEN * 0.25+6.5
    );



    double shootAngle = Math.atan2(BreadConstants.TILE_LEN * 2.6 - shootLocation.y, BreadConstants.TILE_LEN * 2.6 - shootLocation.x) + Math.PI;

    Pose2d shootPose = new Pose2d(
            shootLocation,
            shootAngle
    );

    Pose2d line1Pose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5 - 1.5,
            BreadConstants.TILE_LEN+4,
            Math.PI/2
    );

    Pose2d line2Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 0.5 - 2,
            BreadConstants.TILE_LEN+4,
            Math.PI/2
    );

    Pose2d line3Pose = new Pose2d(
            -BreadConstants.TILE_LEN * 1.5 - 2,
            BreadConstants.TILE_LEN+2,
            Math.PI/2
    );

    Pose2d humanPlayerZone = new Pose2d(
            -BreadConstants.TILE_LEN * 2.5 + 5,
            BreadConstants.TILE_LEN+2,
            Math.PI/2
    );

    double intakePauseY = BreadConstants.TILE_LEN+7;
    double intakeEndY = BreadConstants.TILE_LEN * 2.0+16;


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
            shootPose = new Pose2d(shootPose.position, shootPose.heading.toDouble() + 0.05);
        }



        this.bread.drive.drive.localizer.setPose(poseTransform.map(Pose2dDual.constant(pose,3)).value()); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;
        BreadGlobal.universalDrive = this.bread.drive.drive;

        Action driveToShoot = new SequentialAction(
                drive.actionBuilder(pose,poseTransform)
                        .setTangent(-Math.PI/4)
                        .splineToLinearHeading(new Pose2d(shootPose.position.x, shootPose.position.y, shootPose.heading.toDouble()), -Math.PI/4, superSpeed, superAccel)
                        .build()
        );



//        Action determinePattern = new SequentialAction(
//                drive.actionBuilder(shootPose)
//                        .turnTo(Math.PI * 7/8)
//                        .build(),
//                new AutoActions.DetectPattern()
//        );

        Action driveToFirstLine = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .splineToSplineHeading(line3Pose,Math.PI/2)
                .build();

        Action getFirstLine = getLine(line3Pose, driveToFirstLine);




        Action driveToShootFirstLine =
                drive.actionBuilder(new Pose2d(
                                line3Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ),poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI * 3/4, superSpeed, superAccel)
                        .build();

        Action driveToHPZ = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .splineToSplineHeading(humanPlayerZone,Math.PI/2)
                .build();

        Action getHPZ = getLine(humanPlayerZone, driveToHPZ);

        Action strafeHPZ = new ParallelAction(
                new AutoActions.SpinUpIntakeAction(),
                drive.actionBuilder(new Pose2d(
                        humanPlayerZone.position.x,
                        intakeEndY,
                        Math.PI/2
                ), poseTransform)
                        .strafeToLinearHeading(new Vector2d(humanPlayerZone.position.x-6,
                                intakeEndY), Math.PI/2 + 0.1, superSpeed, superAccel)
                        .build()
        );

        Action driveToShootHPZ =
                drive.actionBuilder(new Pose2d(
                                humanPlayerZone.position.x-6,
                                intakeEndY,
                                Math.PI/2 + 0.1
                        ),poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI * 3/4, superSpeed, superAccel)
                        .build();

        Action driveToHPZ2 = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .splineToSplineHeading(new Pose2d(
                        humanPlayerZone.position.x-6,
                        intakeEndY,
                        Math.PI/2
                ),Math.PI/2)
                .build();

        Action getHPZ2 = getLine(new Pose2d(
                humanPlayerZone.position.x-6,
                intakeEndY,
                Math.PI/2
        ), driveToHPZ);

        Action driveToShootHPZ2 =
                drive.actionBuilder(new Pose2d(
                                humanPlayerZone.position.x-6,
                                intakeEndY,
                                Math.PI/2
                        ),poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPose, -Math.PI * 3/4, superSpeed, superAccel)
                        .build();


        Action gtfo = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .lineToY(shootPose.position.y+10, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShoot),
                correctShootingPosition(),
                fireAll(1.0),
                getFirstLine,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootFirstLine),
                correctShootingPosition(),
                fireAll(1.0),
                getHPZ,
                strafeHPZ,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootHPZ),
                correctShootingPosition(),
                fireAll(1.0),
                getHPZ2,
                new ParallelAction(spinUp(), openGate(), backBallsUp(), driveToShootHPZ2),
                correctShootingPosition(),
                fireAll(1.0),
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
                new ParallelAction(new AutoActions.SpinUpIntakeAction(0.15), driveTo),
                bread.drive.drive.actionBuilder(pose, poseTransform)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(30))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(30))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action correctShootingPosition () {
        return bread.drive.drive.new CorrectionAction(poseTransform.map(Pose2dDual.constant(shootPose,3)).value(), 350);
    }


    public Action spinUp () {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.82 * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
        );
    }

    public Action spinUp (double adjustment) {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(adjustment * BreadConstants.SHOOTER_VELOCITY)
//                new AutoActions.BackTransferAction()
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
                new AutoActions.ShootAllAction(1, threshold,0.3),
                new AutoActions.StopShooterAction(),
                new AutoActions.CloseGateAction()
        );
    }

    public Action fireAll(double threshold, double waitTime) {
        return new SequentialAction(
                new AutoActions.ShootAllAction(1, threshold,0.3),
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
