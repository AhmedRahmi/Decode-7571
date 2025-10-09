package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.util.Imu;


@TeleOp(group = "Tests")
public class SlidesTest extends LinearOpMode {

    public boolean acceptableUp = false;
    public boolean acceptableDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // load motors
        DcMotorEx slides = hardwareMap.get(DcMotorEx.class,"slides");

        slides.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        slides.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while(!isStopRequested()){

            acceptableDown = slides.getCurrentPosition() <= -300;
            acceptableUp = slides.getCurrentPosition() >= -3250;

            if(gamepad1.right_trigger > 0.05 && acceptableDown){
                slides.setPower(1);
            }
            else if (gamepad1.left_trigger > 0.05 && acceptableUp){
                slides.setPower(-1);
            }
            else{
                slides.setPower(0);
            }

            telemetry.addData("Slides Power: ", slides.getPower());
            telemetry.addData("Slides Position: ", slides.getCurrentPosition());
            telemetry.update();
        }
    }
}
