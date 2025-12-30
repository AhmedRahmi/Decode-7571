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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;

import java.util.Arrays;


@Autonomous @Disabled
public class TestForIntakeStuff extends BreadAutonomous {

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

        this.bread.drive.drive = new MecanumDrive(
                hardwareMap,
                pose
        );


        bread.transfer.closeGate();
        bread.transfer.stop();


        MecanumDrive drive = this.bread.drive.drive;


        Action intake = new AutoActions.SpinUpIntakeAction();

        Action backUp = new AutoActions.BackTransferAction();

        waitForStart();

        Actions.runBlocking(new SequentialAction(
            intake,
            new SleepAction(1),
//            spitOut,
//            new SleepAction(1),
            backUp,
            new SleepAction(1)
        ));




    }
}
