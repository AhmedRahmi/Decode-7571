package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Drawing;

import java.util.List;

public abstract class BreadTeleOp extends BreadOpMode {

    public MultipleTelemetry dashTelem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

    public double gyroOffset = 0.0;

    public double modeChangeTime = 0;

    public boolean isRapidFiring = false;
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

        if(BreadGlobal.universalDrive == null) {
            initialize(hardwareMap);
        } else {
            initialize(hardwareMap, BreadGlobal.universalDrive);
        }

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

//        bread.drive.drive.localizer.setPose(BreadGlobal.startPose);

        // apparently motor reverse or not resets between opmodes
        // but since I reuse my mecanumdrive I need to do this to make it work
        bread.drive.drive.leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        bread.drive.drive.leftFront.setDirection(DcMotorSimple.Direction.REVERSE);


        deltaTimer = new ElapsedTime();

        if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            gyroOffset = Math.PI/2;
        } else {
            gyroOffset = -Math.PI/2;
        }


        // actual setup stuff

    }

    public void update() {
        double dt = getDelta();

        resetDelta();

        updateControllerStates();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }


        bread.voltageSensor.newLoop();


        bread.shooter.update();

        PoseVelocity2d vel = bread.drive.drive.updatePoseEstimate();
        Pose2d pose = bread.drive.drive.localizer.getPose();
        double robotYaw = pose.heading.toDouble();

        //drive states
        if (gamepad1.y) {
            gyroOffset = robotYaw;
        }

        Pose2d goalPose;
        Vector2d goalOffset;
        if (BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
            goalOffset = BreadBallistics.getGoalOffset(pose);
            goalPose = new Pose2d(BreadConstants.TILE_LEN * 2.95 + goalOffset.x, BreadConstants.TILE_LEN * 2.95 + goalOffset.y, 0);
        } else {
            goalOffset = BreadBallistics.getGoalOffset(new Pose2d(pose.position.x, -pose.position.y, -pose.heading.toDouble()));
            goalPose = new Pose2d(BreadConstants.TILE_LEN * 2.95 + goalOffset.x, -BreadConstants.TILE_LEN * 2.95 - goalOffset.y, 0);
        }

//        dashTelem.addData("x",goalOffset.x);
//        dashTelem.addData("y",goalOffset.y);
//
//        dashTelem.addData("px",pose.position.x);
//        dashTelem.addData("py",pose.position.y);


        boolean pointAtGoal = gamepad1.x;
        boolean turnIntoMovement = gamepad1.b;
        double headingCorrection = bread.drive.getHeadingCorrection(pose, goalPose, vel);


        double forward;
        double strafe;
        double rotate;

        if(gamepad1.left_trigger > 0.05) {
            if(BreadGlobal.alliance == BreadGlobal.Alliance.BLUE_ALLIANCE) {
                bread.drive.drive.localizer.setPose(new Pose2d(
                        BreadConstants.TILE_LEN * -3 + 9,
                        BreadConstants.TILE_LEN * 3 - 9,
                        Math.PI/2
                ));
            } else {
                bread.drive.drive.localizer.setPose(new Pose2d(
                    BreadConstants.TILE_LEN * -3 + 9,
                        BreadConstants.TILE_LEN * -3 + 9,
                     -Math.PI/2
                ));
            }
        }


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


                if(deltaTimer.milliseconds() - modeChangeTime < 350) {
                    // uwu
                    bread.transfer.stop();
                    dashTelem.addLine("we are waiting for the gate >.<");
                } else if (hawk) {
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

                        modeChangeTime = deltaTimer.milliseconds();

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

                if(deltaTimer.milliseconds() - modeChangeTime < 350) {
                    // uwu
                    bread.transfer.stop();
                    dashTelem.addLine("we are waiting for the gate >.<");
                } else if(fire) {

                    // I guessed 125 in away was farthest second time, good enough
                    if(!isRapidFiring && bread.shooter.isAtSpeed(0.95) && bread.drive.effectiveDist < 125) {
                        isRapidFiring = true;
                    }

                    if(bread.shooter.isAtSpeed(0.95) || isRapidFiring) {
                        bread.transfer.spinUp();
                    } else {
                        bread.transfer.stop();
                    }

                } else {
                    isRapidFiring = false;

                    bread.transfer.stop();

                    if(exitShooting) {
                        currentControlMode = ControlMode.INTAKE;

                        modeChangeTime = deltaTimer.milliseconds();

                        bread.transfer.closeGate();
                        bread.shooter.stop();
                        bread.transfer.stop();
                        bread.intake.stop();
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
