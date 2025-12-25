package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;

@TeleOp @Config
public class FlywheelFeedforwardTuning extends BreadTeleOp {

    public static double kV = 0.00035714285714285714;
    public static double kP = 0.00035714285714285714;

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        PIDFMotor motor = bread.shooter.getFlywheel();

//        kV = motor.getKV();
//        kP = motor.getKPVel();


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();


        double lastTime = deltaTimer.seconds();


        double maxVel = 70;
        double overRun = 1.2;
        double rpmChange = 25;
        double targetRPM = 0;
        boolean goingUp = true;

        while(!isStopRequested()){



            double dt = deltaTimer.seconds() - lastTime;
            lastTime = deltaTimer.seconds();

            if(goingUp) {
                targetRPM += rpmChange * dt;
            } else {
                targetRPM -= rpmChange * dt;
            }

            if(Math.abs (targetRPM) > maxVel * overRun) goingUp = !goingUp;


            motor.setKV(kV);
            motor.setKPVel(kP);

            bread.shooter.spinUp(Range.clip(targetRPM, -maxVel, maxVel));
            bread.shooter.update();




            dashTelem.addData("target", Range.clip(targetRPM, -maxVel, maxVel));
            dashTelem.addData("actual", bread.shooter.getRPS());
            dashTelem.update();
        }
    }
}