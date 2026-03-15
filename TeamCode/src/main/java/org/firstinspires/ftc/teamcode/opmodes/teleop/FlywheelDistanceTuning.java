package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.LynxFirmware;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.bread.BreadBallistics;
import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;

import java.util.List;

@TeleOp @Config @Disabled
public class FlywheelDistanceTuning extends BreadTeleOp {

    public static double FLYWHEEL_RPS = 30;

    enum States {
            INTAKE,
            SHOOT
    }

    @Override
    public void runOpMode() throws InterruptedException {
        setup();
        waitForStart();


        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);


        while(opModeIsActive() && !isStopRequested()) {
            double dt = getDelta();

            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }


            PoseVelocity2d vel = bread.drive.drive.updatePoseEstimate();
            Pose2d pose = bread.drive.drive.localizer.getPose();

            double forward = gamepad1.left_stick_y * 0.8;
            double strafe = -gamepad1.left_stick_x * 0.8;

            Pose2d goalPose = new Pose2d(BreadConstants.TILE_LEN * 3, BreadConstants.TILE_LEN * 3, 0);

            double headingCorr = bread.drive.getHeadingCorrection(pose, goalPose, vel);

            Vector2d difference = goalPose.position.minus(pose.position);

            bread.drive.roadrunnerPIDFOD(pose,vel,Math.atan2(difference.y, difference.x)+Math.PI,forward,strafe, headingCorr, true);


            double distance = goalPose.position.minus(pose.position).norm();


            bread.transfer.stop();
            bread.intake.stop();
            bread.transfer.closeGate();



            if(gamepad1.b) {
                bread.transfer.closeGate();
                bread.intake.spinUp();
                bread.transfer.spinUp();
                bread.shooter.stop();
            } else if(gamepad1.right_trigger > 0.5) {
                bread.transfer.openGate();

                bread.shooter.spinUp(FLYWHEEL_RPS);

                if(bread.shooter.isAtSpeed()) {

                    if(bread.transfer.isBallDetected()) {
                        bread.transfer.passToShooter(deltaTimer.milliseconds());
                    } else {
                        bread.transfer.spinUp();
                    }
                } else {
                    bread.transfer.stop();
//                        bread.transfer.closeGate();
                    bread.transfer.cancelShot();
                }
            }

            bread.shooter.update();

            dashTelem.addData("distance", distance);
            dashTelem.addData("effective distance", bread.drive.effectiveDist);
            dashTelem.addData("targetRPS", FLYWHEEL_RPS);
            dashTelem.addData("realRPS", bread.shooter.getRPS());
            dashTelem.addData("error", bread.drive.lastErrorRadians * distance);
            dashTelem.update();
        }
    }
}
