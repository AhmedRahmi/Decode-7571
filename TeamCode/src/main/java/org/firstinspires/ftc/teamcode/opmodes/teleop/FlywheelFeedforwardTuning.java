package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.opmodes.teleop.FlywheelFeedbackTuning.kI;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;

@TeleOp @Config @Disabled
public class FlywheelFeedforwardTuning extends BreadTeleOp {

    public static double alpha = 0.01;
    public static double kA = 0.0005;
    public static double kP = 0.0035;
    public static double kStatic = 0.006;
    public static double kV = 0.0052;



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


        double maxVel = 75;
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


            motor.setFeedforward(kStatic, kV, kA);
//            motor.setEncoderTau(alpha);
            motor.setFeedback(kP, kI);

            bread.shooter.spinUp(Range.clip(targetRPM, -maxVel, maxVel));
            bread.shooter.update();




            dashTelem.addData("target", Range.clip(targetRPM, -maxVel, maxVel));
            dashTelem.addData("actual", bread.shooter.getRPS());
            dashTelem.addData("estimated", motor.getEstimatedVel() / BreadConstants.SHOOTER_TPR);
            dashTelem.addData("resid", bread.shooter.getRPS() * BreadConstants.SHOOTER_TPR - motor.getEstimatedVel()  );
            dashTelem.addData("deltaTime", dt);
            dashTelem.update();
        }
    }
}