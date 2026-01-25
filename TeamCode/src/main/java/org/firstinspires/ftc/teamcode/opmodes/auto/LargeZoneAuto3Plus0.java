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


public abstract class LargeZoneAuto3Plus0 extends BreadAutonomous {

    PoseMap poseTransform;

    Pose2d pose = new Pose2d(
            BreadConstants.TILE_LEN * 2 - BreadConstants.BOT_LENGTH*0.5 + 2,
            BreadConstants.TILE_LEN * 3 - 9 - BreadConstants.BOT_WIDTH*0.5,
            Math.PI
    );

    Pose2d shootPose = new Pose2d(
            BreadConstants.TILE_LEN * 0.5 - 4,
            BreadConstants.TILE_LEN * 0.5,
            -Math.PI * 3/4 - 0.05
    );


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




        Action gtfo = drive.actionBuilder(shootPose, poseTransform)
                .setTangent(Math.PI * 3/4)
                .lineToY(shootPose.position.y+10, superSpeed,superAccel)
                .build();

        Action fullAuto = new SequentialAction(
                new ParallelAction(spinUp(), backBallsUp(), driveToShoot),
                fireAll(),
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
        return bread.drive.drive.new CorrectionAction(shootPose, 100);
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
                new SleepAction(0.2),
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
