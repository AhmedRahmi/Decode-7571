package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;


@TeleOp(group = "Tests")
public class AngleAdjusterTest extends LinearOpMode {

    public boolean acceptableUp = false;
    public boolean acceptableDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // load motors
        DcMotorEx angleAdjuster = hardwareMap.get(DcMotorEx.class,"angleAdjuster");

        angleAdjuster.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        angleAdjuster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while(!isStopRequested()){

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
            telemetry.update();
        }
    }
}
