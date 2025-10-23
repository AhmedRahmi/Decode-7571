package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;

@Autonomous
public class
CycleSample extends BreadAutonomous {

    MecanumDrive drive;

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        AutoActions.setBreadBot(this.bread);

        ElapsedTime timer = new ElapsedTime();


        this.bread.drive.drive = new MecanumDrive(hardwareMap, new Pose2d(BreadConstants.TILE_LEN * -1.5, BreadConstants.TILE_LEN * -3 + BreadConstants.BOT_WIDTH * 0.5, 0));

        drive = this.bread.drive.drive;



        Action driveToDepositLocation = new ParallelAction(
                drive.actionBuilder(drive.localizer.getPose())
                        .setTangent(Math.toRadians(135))
                        .splineToSplineHeading(new Pose2d(BreadConstants.TILE_LEN * -2.4, BreadConstants.TILE_LEN * -2.4 - 3, Math.toRadians(45)), Math.PI)
                        .build(),
                new AutoActions.SetBasketAngle(),
                new AutoActions.SetWristFloor()
        );

        Action depositSampleSequence = getDepositAction();

        Action cycle = new SequentialAction(
                cycleSample(new Vector2d(BreadConstants.TILE_LEN * -2.0 + 3.0, -BreadConstants.TILE_LEN - 1.5 - BreadConstants.BOT_WIDTH), true),
                getDepositAction(),
                cycleSample(new Vector2d(BreadConstants.TILE_LEN * -2.0 + 3.0 - 10.0, -BreadConstants.TILE_LEN - 1.5 - BreadConstants.BOT_WIDTH), false)
        );

        bread.arm.raiseForInspection();
        bread.hand.unclamp();


        while (!isStarted()){
            if(gamepad1.a || gamepad2.a){
                this.bread.hand.clamp();
            }

            telemetry.addData("Status", "Initialized");
            telemetry.update();
        }

        // autonomous begins here

        timer.reset();

        Actions.runBlocking(driveToDepositLocation);
        Actions.runBlocking(depositSampleSequence);
        Actions.runBlocking(cycle);




    }

    Action getDepositAction () {
        return new SequentialAction(
                new AutoActions.SetSlidesExtended(),
                new SleepAction(2.0),
                new AutoActions.SetHandDepoBasket(),
                new SleepAction(0.75),
                new AutoActions.SetClaw(true),
                new AutoActions.SetWristFloor(),
                new SleepAction(0.5),
                new AutoActions.SetSlidesHome(),
                new AutoActions.SetRestingAngle()
        );
    }

    Action cycleSample (Vector2d target, boolean raise) {
        Action driveTo = drive.actionBuilder(new Pose2d(BreadConstants.TILE_LEN * -2.4, BreadConstants.TILE_LEN * -2.4 - 3, Math.toRadians(45)))
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(target.x, target.y, Math.toRadians(90)), Math.toRadians(90))
                .build();

        Action setWrist = new SequentialAction(
                new AutoActions.SetClaw(true),
                new AutoActions.SetWristFloor()
        );

        Action driveBack = new ParallelAction(drive.actionBuilder(new Pose2d(target.x, target.y, 0))
                .setTangent(Math.toRadians(-90))
                .splineToLinearHeading(new Pose2d(BreadConstants.TILE_LEN * -2.4, BreadConstants.TILE_LEN * -2.4 - 3, Math.toRadians(45)), Math.PI)
                .build(),
                new AutoActions.SetBasketAngle()
        );

        if (!raise) {driveBack = new SleepAction(1);}

        return new SequentialAction(
                setWrist,
                driveTo,
                new AutoActions.SetClaw(false),
                new SleepAction(0.25),
                driveBack
        );
    }
}
