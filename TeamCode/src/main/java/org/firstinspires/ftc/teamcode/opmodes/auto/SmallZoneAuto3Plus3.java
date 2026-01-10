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
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadGlobal;

import java.util.Arrays;



public abstract class SmallZoneAuto3Plus3 extends BreadAutonomous {


    PoseMap poseTransform;

    Pose2d pose = new Pose2d(
            -BreadConstants.TILE_LEN * 3 + BreadConstants.BOT_LENGTH*0.5,
            BreadConstants.TILE_LEN - BreadConstants.BOT_WIDTH*0.5,
            Math.PI
    );
    Vector2d shootLocation = new Vector2d(
            -BreadConstants.TILE_LEN * 2 - 1,
            BreadConstants.TILE_LEN * 0.25 + 1
    );



    double shootAngle = Math.atan2(BreadConstants.TILE_LEN * 2.30 - shootLocation.y, BreadConstants.TILE_LEN * 2.5 - shootLocation.x) + Math.PI;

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

    double intakePauseY = BreadConstants.TILE_LEN+7;
    double intakeEndY = BreadConstants.TILE_LEN * 2.0+7.5;


    public void runAuto(PoseMap poseTransform) {

        this.poseTransform = poseTransform;

        setup();

        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            Vector2d shootLocation = new Vector2d(
                    -BreadConstants.TILE_LEN * 2 - 3,
                    BreadConstants.TILE_LEN * 0.25 + 3
            );



            double shootAngle = Math.atan2(BreadConstants.TILE_LEN * 2.36 - shootLocation.y, BreadConstants.TILE_LEN * 2.5 - shootLocation.x) + Math.PI;

            shootPose = new Pose2d(
                    shootLocation,
                    shootAngle
            );
        }

        AutoActions.setBreadBot(this.bread);


        ElapsedTime timer = new ElapsedTime();

        VelConstraint superSpeed = new MinVelConstraint(Arrays.asList(
                bread.drive.drive.kinematics.new WheelVelConstraint(70), // TIL
                new AngularVelConstraint(MecanumDrive.PARAMS.maxAngVel)
        ));

        AccelConstraint superAccel = new ProfileAccelConstraint(-50, 70);



        this.bread.drive.drive.localizer.setPose(poseTransform.map(Pose2dDual.constant(pose,3)).value()); // TODO: we gon try ts but lets not get too mad if it breaks


        bread.transfer.closeGate();
        bread.transfer.stop();



        MecanumDrive drive = this.bread.drive.drive;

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

        Pose2d shootPoseFirst = shootPose;
        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            shootPoseFirst = new Pose2d(shootPose.position.x - 1, shootPose.position.y + 1, shootPose.heading.toDouble());
        }

        Action driveToShootFirstLine =
                drive.actionBuilder(new Pose2d(
                                line3Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ),poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPoseFirst, -Math.PI * 3/4, superSpeed, superAccel)
                        .build();



        Action driveToSecondLine = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/8)
                .splineToSplineHeading(line2Pose,Math.PI/2)
                .build();

        Action getSecondLine = getLine(line2Pose, driveToSecondLine);


        Pose2d shootPoseSecond = shootPose;
        if(BreadGlobal.alliance == BreadGlobal.Alliance.RED_ALLIANCE) {
            shootPoseSecond = new Pose2d(shootPose.position.x - 1, shootPose.position.y + 1, shootPose.heading.toDouble());
        }

        Action driveToShootSecondLine =
                drive.actionBuilder(new Pose2d(
                                line2Pose.position.x,
                                intakeEndY,
                                Math.PI/2
                        ),poseTransform)
                        .setTangent(-Math.PI/2)
                        .splineToSplineHeading(shootPoseSecond, -Math.PI * 7/8, superSpeed, superAccel)
                        .build();


        Action gtfo = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .lineToY(shootPose.position.y+10, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), backBallsUp(), driveToShoot),
                correctShootingPosition(),
                fireAll(1.0),
                getFirstLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootFirstLine),
                correctShootingPosition(),
                fireAll(1.0),
                getSecondLine,
                new ParallelAction(spinUp(), backBallsUp(), driveToShootSecondLine),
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
                        new AutoActions.UpdateSubsystemsAction()
                )
        );

        drive.updatePoseEstimate();
        BreadGlobal.startPose = drive.localizer.getPose();
    }

    public Action getLine(Pose2d pose, Action driveTo) {
        return new SequentialAction(
                new ParallelAction(new AutoActions.SpinUpIntakeAction(0.15), driveTo),
                bread.drive.drive.actionBuilder(pose, poseTransform)
                        .setTangent(Math.PI/2)
                        .lineToY(intakePauseY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(12))))
                        .lineToY(intakeEndY, new MinVelConstraint(Arrays.asList(new TranslationalVelConstraint(12))))
                        .build(),
                new AutoActions.StopIntakeAction(),
                new AutoActions.StopTransferAction()
        );
    }

    public Action correctShootingPosition () {
        return bread.drive.drive.new CorrectionAction(poseTransform.map(Pose2dDual.constant(shootPose,3)).value(), 300);
    }


    public Action spinUp () {
        return new ParallelAction(
                new AutoActions.SpinUpShooterAction(0.84 * BreadConstants.SHOOTER_VELOCITY)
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

    public Action fireAll(double threshold) {
        return new SequentialAction(
                new AutoActions.OpenGateAction(),
                new SleepAction(0.2),
                new AutoActions.ShootAllAction(1,threshold),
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
