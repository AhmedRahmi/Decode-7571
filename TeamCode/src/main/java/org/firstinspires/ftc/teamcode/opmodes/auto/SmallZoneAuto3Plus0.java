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


public abstract class SmallZoneAuto3Plus0 extends BreadAutonomous {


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


        Action gtfo = drive.actionBuilder(shootPose,poseTransform)
                .setTangent(Math.PI/4)
                .lineToY(shootPose.position.y+10, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), backBallsUp(), driveToShoot),
                correctShootingPosition(),
                fireAll(1.0),
                gtfo,
                new SleepAction(1)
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
