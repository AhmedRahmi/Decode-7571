package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;

@TeleOp @Config @Disabled
public class DriveLateralFeedbackTuning extends BreadTeleOp {





    @Override
    public void runOpMode() throws InterruptedException {

        setup();

//        kV = motor.getKV();
//        kP = motor.getKPVel();


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();


        double startTime = deltaTimer.seconds();
        double maxSpeed = 0.9;

        double target = 0;

        PoseVelocity2d vel = bread.drive.drive.updatePoseEstimate();
        Pose2d pose = bread.drive.drive.localizer.getPose();

        double gyroOffset = pose.heading.toDouble();


        while(!isStopRequested()){

            double period = (deltaTimer.seconds() - startTime) % 8;

            vel = bread.drive.drive.updatePoseEstimate();
            pose = bread.drive.drive.localizer.getPose();
            gyroOffset = pose.heading.toDouble(); // so forward stays forward

            if(period <= 2) {
                target = maxSpeed;
            } else if (period <= 4) {
                target = 0;
            } else if (period <= 6) {
                target = -maxSpeed;
            } else {
                target = 0;
            }

            bread.drive.roadrunnerPIDFOD(pose, vel, gyroOffset, 0, -target, 0, false);


            double[] vels = bread.drive.getSmootherData();

            dashTelem.addData("target", target);
            dashTelem.addData("yv", vels[2]);
            dashTelem.addData("ya", vels[3]);
            dashTelem.addData("actual", vel.linearVel.y/ BreadConstants.MAX_LATERAL_VEL);

            dashTelem.update();

        }
    }
}