package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;

@Autonomous
public class CycleSpecimen extends BreadAutonomous {

    MecanumDrive drive;

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        AutoActions.setBreadBot(this.bread);

        ElapsedTime timer = new ElapsedTime();


        this.bread.drive.drive = new MecanumDrive(hardwareMap, new Pose2d(BreadConstants.BOT_WIDTH * 0.5, BreadConstants.TILE_LEN * -3 + BreadConstants.BOT_LENGTH * 0.5, Math.toRadians(90)));

        drive = this.bread.drive.drive;


        Action driveToDepo = drive.actionBuilder(drive.localizer.getPose())
                .lineToY(BreadConstants.TILE_LEN * -1.5)
                .build();

        Action depoSamples = drive.actionBuilder(new Pose2d(BreadConstants.TILE_LEN * 0.5,BreadConstants.TILE_LEN * -1.5,Math.toRadians(90)))
                .setTangent(0)
                .lineToX(BreadConstants.TILE_LEN * 1.5)
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(BreadConstants.TILE_LEN * 2, BreadConstants.TILE_LEN * -0.5), 0)
                .lineToY(BreadConstants.TILE_LEN * -2.5 - BreadConstants.BOT_LENGTH * 0.5)
                .setTangent(Math.toRadians(90))
                .lineToY(BreadConstants.TILE_LEN * -2.5 + BreadConstants.BOT_LENGTH * 0.5)
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(BreadConstants.TILE_LEN * 3 - BreadConstants.BOT_WIDTH * 0.5 -1, BreadConstants.TILE_LEN * -0.0), 0)
                .setTangent(Math.toRadians(90))
                .lineToY(BreadConstants.TILE_LEN * -2.5 + BreadConstants.BOT_LENGTH * 0.5)
                .build();

        Action doCycles = new SequentialAction(

                doCycle()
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


        Actions.runBlocking(driveToDepo);
        Actions.runBlocking(scoreOnBar());
//        Actions.runBlocking(depoSamples);


    }

    Action scoreOnBar () {
        return new SequentialAction(
                new AutoActions.SetSpeciAngle(),
                new AutoActions.SetSlidesExtended(),
                new AutoActions.SetWristFloor()
        );
    }

    Action doCycle () {


        return new SequentialAction(

        );
    }

}