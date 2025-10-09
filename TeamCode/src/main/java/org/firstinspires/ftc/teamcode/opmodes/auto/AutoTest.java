package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.bread.AutoActions;
import org.firstinspires.ftc.teamcode.lib.bread.BreadAutonomous;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.util.ImuPIDController;
import org.openftc.easyopencv.OpenCvCameraRotation;

@Autonomous
public class AutoTest extends BreadAutonomous {

    MecanumDrive drive;

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        AutoActions.setBreadBot(this.bread);

        ElapsedTime timer = new ElapsedTime();

        this.bread.drive.drive = new MecanumDrive(hardwareMap, new Pose2d(BreadConstants.TILE_LEN * -1.5, BreadConstants.TILE_LEN * -3 + BreadConstants.BOT_WIDTH * 0.5, 0));

        drive = this.bread.drive.drive;

        while (!isStarted()) {

            if(gamepad1.a || gamepad2.a){
                this.bread.hand.clamp();
            }

            telemetry.addData("Status: ", "Initialized");
            telemetry.update();

        }

        // autonomous begins here


        while (opModeIsActive()) {

        }


    }

}
