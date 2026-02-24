package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Drawing;

import java.util.List;

public abstract class BreadTeleOp extends BreadOpMode {

    public MultipleTelemetry dashTelem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

    public double gyroOffset = 0.0;

    public double shootStart = 0;
    int shotStatus;


    double lastDt = 0.023;

    public enum ControlMode {
        INTAKE,
        SHOOT
    }

    double shooterPercent;


    public ElapsedTime deltaTimer;

    List<LynxModule> allHubs;

    private ControlMode currentControlMode = ControlMode.INTAKE;


    private int returnStepNumber = 0;

    public void setup() {

        initialize(hardwareMap);

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        bread.drive.drive = BreadGlobal.universalDrive;

        bread.drive.drive.localizer.setPose(BreadGlobal.startPose);

        deltaTimer = new ElapsedTime();

        if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            gyroOffset = Math.PI/2;
        } else {
            gyroOffset = -Math.PI/2;
        }

    }

    public void update() {
        double dt = getDelta();

        resetDelta();

        updateControllerStates();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }


        bread.voltageSensor.newLoop();
        if(dt < 0.01) bread.transfer.updateRangeSensor();


        bread.shooter.update();

        PoseVelocity2d vel = bread.drive.drive.updatePoseEstimate();
        Pose2d pose = bread.drive.drive.localizer.getPose();
        double robotYaw = pose.heading.toDouble();

        //drive states
        if (gamepad1.y) {
            gyroOffset = robotYaw;
        }

        Pose2d goalPose;
        if (BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            goalPose = new Pose2d(BreadConstants.TILE_LEN * 2.8, BreadConstants.TILE_LEN * 2.8, 0);
        } else {
            goalPose = new Pose2d(BreadConstants.TILE_LEN * 2.8, -BreadConstants.TILE_LEN * 2.8, 0);
        }


        boolean pointAtGoal = gamepad1.x;
        boolean turnIntoMovement = gamepad1.b;
        double headingCorrection = bread.drive.getHeadingCorrection(pose, goalPose, vel);


        double forward;
        double strafe;
        double rotate;

        //drive -- fast, slow, reg
        if (gamepad1.a) {
            forward = Range.clip(-gamepad1.left_stick_y, -1, 1);
            strafe = Range.clip(gamepad1.left_stick_x, -1, 1);
            rotate = Range.clip(gamepad1.right_stick_x, -1, 1);
        } else if (gamepad1.right_trigger > 0.05) {
            forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.27;
            strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.27;
            rotate = Range.clip(gamepad1.right_stick_x, -1, 1) * 0.23;
        } else {
            forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.7;
            strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.7;
            rotate = Range.clip(gamepad1.right_stick_x, -1, 1) * 0.45;
        }

        double turnIntoMovementCorrection = bread.drive.getSpeedDriveCorrection(pose, gyroOffset, forward, strafe);

//        bread.drive.vanilaFOD(robotYaw, gyroOffset, forward, strafe, rotate);

        boolean oscillationResetControllers = gamepad1.right_bumper;

        double[] powers;

        double a = deltaTimer.seconds();

        if (oscillationResetControllers) {
            powers = bread.drive.roadrunnerPIDFOD(pose, vel, gyroOffset, 0, 0, 0, false);
            bread.drive.drive.setMotorPowers(0, 0, 0, 0);
        } else if (pointAtGoal) {
            powers =bread.drive.roadrunnerPIDFOD(pose, vel, gyroOffset, forward, strafe, headingCorrection, true);
        } else if(turnIntoMovement && turnIntoMovementCorrection != 0) {
            powers = bread.drive.roadrunnerPIDFOD(pose, vel, gyroOffset, forward, strafe, turnIntoMovementCorrection, true);
        } else {
            powers = bread.drive.roadrunnerPIDFOD(pose, vel, gyroOffset, forward, strafe, rotate, false);
        }

        double timeToDoDriveCalcs = deltaTimer.seconds() - a;


//        dashTelem.addData("drive lf:", powers[0]);
//        dashTelem.addData("drive lb:", powers[1]);
//        dashTelem.addData("drive rb:", powers[2]);
//        dashTelem.addData("drive rf:", powers[3]);
//
        dashTelem.addData("drive time:", timeToDoDriveCalcs);

        switch (this.currentControlMode) {


            case INTAKE:

                boolean hawk = gamepad2.b;
                boolean tuah = gamepad2.x;
                boolean backBalls = gamepad2.a;

                boolean startShooting = gamepad2.right_trigger > 0.95;

//                gamepad1.rumble();


                if (pointAtGoal) {
                    double shooterRPM = BreadBallistics.getFlywheelVelocityStationary(bread.drive.effectiveDist);
                    bread.shooter.spinUp(shooterRPM);
                } else {
                    bread.shooter.stop();
                }


                bread.transfer.closeGate();


                if (hawk) {
                    bread.intake.spinUp();
                    bread.transfer.spinUp();
                } else if (tuah) {
                    bread.transfer.spitOut();
                    bread.intake.spitOut();
                } else if (backBalls) {
                    bread.intake.spinUp();
                    bread.transfer.spitOut();
                } else {
                    bread.intake.stop();
                    bread.transfer.stop();

                    if (startShooting) {
                        currentControlMode = ControlMode.SHOOT;

                        shootStart = deltaTimer.milliseconds();

                        // code for initializing SHOOT
                        double shooterRPM = BreadBallistics.getFlywheelVelocityStationary(bread.drive.effectiveDist);

                        bread.shooter.spinUp(shooterRPM);
                    }

                }

                break;

            case SHOOT:

                boolean fire = gamepad2.right_trigger > 0.95 || gamepad2.left_trigger > 0.95;
                boolean exitShooting = gamepad2.b || gamepad2.x || gamepad2.a;

                bread.transfer.openGate();

                shotStatus = -2;


                shooterPercent = 1700.0 / 2380.0;


                if (gamepad2.left_trigger > 0.95) {
                    shooterPercent = 2200.0 / 2380.0;
                } else if (gamepad2.dpad_left) {
                    shooterPercent = 1600.0 / 2380.0;
                } else if (gamepad2.dpad_down) {
                    shooterPercent = 1650.0 / 2380.0;
                } else if (gamepad2.dpad_right) {
                    shooterPercent = 1750.0 / 2380.0;
                } else if (gamepad2.dpad_up) {
                    shooterPercent = 1800.0 / 2380.0;
                }

                double shooterRPM = BreadBallistics.getFlywheelVelocityStationary(bread.drive.effectiveDist);

                bread.shooter.spinUp(shooterRPM);

                if(deltaTimer.milliseconds() - shootStart < 150) {
                    // uwu
                    dashTelem.addLine("we are waiting for the gate >.<");
                } else if(fire) {


                    if(bread.shooter.isAtSpeed() || bread.transfer.isShooting()) {

                        if(bread.transfer.isBallDetected() || bread.transfer.isShooting()) {
                            shotStatus = bread.transfer.passToShooter(deltaTimer.milliseconds());
                        } else {
                            bread.transfer.cancelShot();
                            bread.transfer.spinUp();
                        }

                        if(gamepad2.left_trigger > 0.95) {
                            bread.transfer.spinUp();
                        }
                    } else {


                        if(!bread.transfer.isBallDetected()) {
                            bread.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
                        } else {
                            bread.transfer.stop();
                        }
//                        bread.transfer.closeGate();
                        bread.transfer.cancelShot();

                    }

                } else {
                    bread.transfer.cancelShot();


                    bread.transfer.stop();

                    if(exitShooting) {
                        currentControlMode = ControlMode.INTAKE;

                        bread.transfer.closeGate();
                        bread.shooter.stop();
                        bread.transfer.spinUp();
                        bread.intake.spinUp();

                    }
                }



                break;


        }

        //updateBallScore....//

        //telemetry...//

        lastDt = dt * 0.1 + lastDt * 0.9;

        dashTelem.addData("loop time: ", lastDt * 1000);
//        dashTelem.addData("Control Mode: ", this.currentControlMode);
//        dashTelem.addData("Flywheel Rot/Sec: ", this.bread.shooter.getRPS());
//        dashTelem.addData("Target Rot/Sec: ", BreadBallistics.getFlywheelVelocityStationary(bread.drive.effectiveDist));
//        dashTelem.addData("Color Sensor: ",bread.transfer.telemLog4ColSense());
//        dashTelem.addData("greenScore", bread.transfer.getBallScore());


//        double[] vels = bread.drive.getSmootherData();
//
//        dashTelem.addData("xv", vels[0]);
//        dashTelem.addData("xa", vels[1]);
//        dashTelem.addData("yv", vels[2]);
//        dashTelem.addData("ya", vels[3]);
//        dashTelem.addData("hv", vels[4]);
//        dashTelem.addData("ha", vels[5]);


//        dashTelem.addData("vel", vel.linearVel.norm());
//
//        dashTelem.addData("range", bread.transfer.range);
//        dashTelem.addData("shotStatus", shotStatus);


//        dashTelem.addData("headingCorrection", headingCorrection / BreadConstants.MAX_ANGULAR_VEL);


        TelemetryPacket packet = new TelemetryPacket();
        packet.fieldOverlay().setStroke("#3F51B5");
        packet.fieldOverlay().setFill("#3F51B5");
        Drawing.drawRobot(packet.fieldOverlay(), pose);
        packet.fieldOverlay().fillCircle(goalPose.position.x, goalPose.position.y, 2);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);

        dashTelem.update();

        }

}
