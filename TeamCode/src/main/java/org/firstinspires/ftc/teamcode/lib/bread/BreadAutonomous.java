package org.firstinspires.ftc.teamcode.lib.bread;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.opMode;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.lib.pipelines.OpenCVPipelineTest;
import org.firstinspires.ftc.teamcode.lib.pipelines.TSEDetectionPipeline;
import org.firstinspires.ftc.teamcode.lib.util.ImuPIDController;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;
import java.util.concurrent.TimeUnit;

public abstract class BreadAutonomous extends BreadOpMode {

    public ElapsedTime timer = new ElapsedTime();

    boolean arrived = false;

    int spikeMark = 0;

    public ImuPIDController pid = new ImuPIDController(BreadConstants.IMU_P, BreadConstants.IMU_I, BreadConstants.IMU_D);


    public void setup() {

        initialize(hardwareMap);

    }


    public void turnNoPID(double degrees, double time){
        timer.reset();
        bread.imu.resetAngle();
        double error = degrees;
        while (opModeIsActive() && Math.abs(error) > 2){
            double motorPower = (error < 0 ? -0.6 : 0.6);
            bread.drive.setPowers(-0.83*motorPower, -motorPower, motorPower, 0.83*motorPower);
            error = degrees - bread.imu.getAngle();
            telemetry.addData("error", error);
            telemetry.update();
        }
        bread.drive.setPowers(0,0,0,0);
    }


    public void turnToPID(double degrees, double time) {

        timer.reset();
        telemetry.addLine("Starting pleuh");
        pid.setGains(BreadConstants.IMU_P, BreadConstants.IMU_I, BreadConstants.IMU_D);
        pid.resetIntegral();

        // double time =

        while ( Math.abs(degrees - bread.imu.getAngleDegrees()) > 2  && opModeIsActive() && timer.seconds() < time) {

//        while (opModeIsActive()) {

            pid.setGains(BreadConstants.IMU_P, BreadConstants.IMU_I, BreadConstants.IMU_D);

            double power = pid.PIDControl(Math.toRadians(degrees), Math.toRadians(bread.imu.getAngleDegrees()));

            power = Math.sqrt(Range.clip(Math.abs(power),0,1)) * Math.signum(power);

            bread.drive.setPowers(-0.83 * power, -power, power, 0.83 * power);




            telemetry.addData("degrees: ", degrees);
            telemetry.addData("current: ", bread.imu.getAngleDegrees());
            telemetry.addData("powers: ", power);
            telemetry.addData("Gains P: ", BreadConstants.IMU_P);
            telemetry.addData("Gains I: ", BreadConstants.IMU_I);
            telemetry.addData("Gains D: ", BreadConstants.IMU_D);
            telemetry.addData("I", pid.integralSum * BreadConstants.IMU_I);

            telemetry.addLine("currently pleuhhing");
            telemetry.update();

        }

        bread.drive.setPowers(0,0,0,0);
    }

    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double leftFrontPower = x - y - yaw;
        double rightFrontPower = x + y + yaw;
        double leftBackPower = x + y - yaw;
        double rightBackPower = x - y + yaw;

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        // Send powers to the wheels.
        bread.drive.setPowers(0.83 * leftFrontPower, leftBackPower, rightBackPower, 0.83 * rightFrontPower);
    }




}
