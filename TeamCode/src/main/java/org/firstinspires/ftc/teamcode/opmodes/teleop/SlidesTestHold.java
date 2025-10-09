package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lib.util.GamepadEx;


@TeleOp(group = "Tests")
public class SlidesTestHold extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        // load motors
        DcMotorEx slides = hardwareMap.get(DcMotorEx.class,"slides");

        slides.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        slides.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotorEx angleAdjuster = hardwareMap.get(DcMotorEx.class,"angleAdjuster");

        angleAdjuster.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        angleAdjuster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        GamepadEx gamepadEx1 = new GamepadEx(gamepad1);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while(!isStopRequested()){

            gamepadEx1.updateControllerStates();

            if(gamepad1.right_trigger > 0.05){
                angleAdjuster.setPower(0.25);
            }
            else if (gamepad1.left_trigger > 0.05){
                angleAdjuster.setPower(-0.25);
            }
            else{
                angleAdjuster.setPower(0);
            }

            telemetry.addData("Angle Adjuster Power: ", angleAdjuster.getPower());
            telemetry.addData("Angle Adjuster Position: ", angleAdjuster.getCurrentPosition());

            if (gamepadEx1.y_pressed){
                slides.setTargetPosition(-2000);
                slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                slides.setVelocity(1500);
            }
            if (gamepadEx1.b_pressed){
                slides.setTargetPosition(-215);
                slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                slides.setVelocity(1500);
            }

            telemetry.addData("Slides Position: ", slides.getCurrentPosition());
            telemetry.update();
        }
    }
}
