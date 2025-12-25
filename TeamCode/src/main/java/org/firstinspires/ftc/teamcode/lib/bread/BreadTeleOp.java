package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.util.AngleHelper;
import org.firstinspires.ftc.teamcode.lib.util.MathUtils;

public abstract class BreadTeleOp extends BreadOpMode {


    public MultipleTelemetry dashTelem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

    public double gyroOffset = 0.0;

    public enum ControlMode {
        INTAKE,
        SHOOT
    }


    public ElapsedTime deltaTimer;



    private ControlMode currentControlMode = ControlMode.INTAKE;


    private int returnStepNumber = 0;

    public void setup() {

        initialize(hardwareMap);

        deltaTimer = new ElapsedTime();

    }

    public void update() {
        double delta = getDelta();

        resetDelta();

        updateControllerStates();

        //drive states
        if (gamepad1.y) {
            gyroOffset = super.bread.imu.getAngleRadians();
        }


        //drive -- fast, slow, reg
        if (gamepad1.a) {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1);
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1);
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1);

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);

        } else if (gamepad1.right_trigger > 0.05) {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.3;
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.45;
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1) *0.3;

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);

        } else {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.8;
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.9;
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1) * 0.5;

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);
        }

        bread.transfer.updateColor();
        bread.transfer.updateBallScore();
        bread.shooter.update();

        switch (this.currentControlMode){


            case INTAKE:

                boolean runIntake = gamepad2.b;
                boolean tuah = gamepad2.x;

                boolean trigger = gamepad2.right_trigger > 0.95;

//                gamepad1.rumble();


                if(runIntake) {
                    bread.intake.spinUp();
                    bread.transfer.spinUp();
                } else if (tuah) {
                    bread.transfer.spitOut();
                    bread.intake.spitOut();
                } else {
                    bread.intake.stop();
                    bread.transfer.stop();

                    if(trigger) {
                        currentControlMode = ControlMode.SHOOT;

                        // code for initializing SHOOT
                        bread.shooter.spinUp(BreadConstants.SHOOTER_VELOCITY * 0.7);
//                        bread.vision.lookUp();
                    }

                }

                break;

            case SHOOT:

                boolean fire = gamepad2.right_trigger > 0.95;
                boolean exitShooting = gamepad2.b;


                bread.shooter.spinUp(BreadConstants.SHOOTER_VELOCITY * 0.70);


                if(fire) {
                    bread.transfer.openGate();

                    if(bread.shooter.isAtSpeed()) {
                        bread.transfer.passToShooter(deltaTimer.milliseconds());
                    } else {
                        bread.transfer.stop();

                        bread.transfer.cancelShot();
                    }

                } else {
                    bread.transfer.cancelShot();

                    bread.transfer.closeGate();
                    bread.transfer.stop();

                    if(exitShooting) {
                        currentControlMode = ControlMode.INTAKE;

                        bread.shooter.stop();
                        bread.transfer.spinUp();
                        bread.intake.spinUp();

                    }
                }



                break;


        }

        //updateBallScore....//

        //telemetry...//
        dashTelem.addData("Control Mode: ", this.currentControlMode);
        dashTelem.addData("Flywheel Rot/Sec: ", this.bread.shooter.getRPS());
        dashTelem.addData("Target Rot/Sec: ", BreadConstants.SHOOTER_VELOCITY);
        dashTelem.addData("Color Sensor: ",bread.transfer.telemLog4ColSense());
        dashTelem.addData("greenScore", bread.transfer.getBallScore());
//        dashTelem.addData("f", bread.transfer.getBallScore());
//        telemetry.addData("Sample Level: ", this.sampleLevel);
//        telemetry.addData("Left Perpendicular: ", this.leftPickUp);
//        telemetry.addData("Right Perpendicular: ", this.perpendicularPickUp);
//        telemetry.addData("Return Step Number: ", this.returnStepNumber);
//        telemetry.addData("Deposit Step Number: ", this.depositStepNumber);
//        telemetry.addData("Extend: ", this.extended);
//        telemetry.addData("Wall Pickup: ", this.wall);
//        telemetry.addData("Climb: ", this.climbed);
//        telemetry.addData("Gyro offset: ", this.gyroOffset);
//        telemetry.addData("Slides Tick Position: ", this.bread.slidesSystem.getRawPosition());
//        telemetry.addData("Arm Tick Position: ", this.bread.arm.getRawPosition());

        dashTelem.update();

        }

}
