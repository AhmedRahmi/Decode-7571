package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;

@TeleOp @Config @Disabled
public class FlywheelFeedbackTuning extends BreadTeleOp {

    public static double Q = 50;
    public static double R = 500;
    public static double encoderTau = 0.002;
    public static double kA = 0.00014;
    public static double kI = 0;
    public static double kP = 0.0045;
    public static double kStatic = 0;
    public static double kV = 0.00043;
    public static double maxAcc = 2000;
    public static double maxJerk = 100000;
    public static double trajectoryTau = 0.04;






    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        PIDFMotor motor = bread.shooter.getFlywheel();

//        kV = motor.getKV();
//        kP = motor.getKPVel();


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        double initialVoltage = bread.drive.drive.voltageSensor.getVoltage();

        waitForStart();


        double lastTime = deltaTimer.seconds();

        double startTime = lastTime;



        double targetRPS = 75;

        while(!isStopRequested()){



            double dt = deltaTimer.seconds() - lastTime;
            lastTime = deltaTimer.seconds();


            double period = (lastTime - startTime) % 40;

            if(period <= 10) {
                targetRPS = 66.45;
            } else if(period <= 20) {
                targetRPS = 50;
            } else if(period <= 30) {
                targetRPS = 0;
            } else {
                targetRPS = 50;
            }

            motor.setFeedforward(kStatic, kV, kA, 0);
//            motor.setEncoderTau(encoderTau);
            motor.setFilterNoises(Q,R);
            motor.setTrajectoryLimits(trajectoryTau, maxJerk, maxAcc);
            motor.setFeedback(kP, kI);


            double voltage = bread.voltageSensor.getVoltage();

            bread.shooter.spinUp(targetRPS);
            bread.shooter.update();



            dashTelem.addData("model stuff!:", motor.modelEst / BreadConstants.SHOOTER_TPR);
            dashTelem.addData("target", targetRPS);
            dashTelem.addData("smoothed", motor.getTargetVel() / BreadConstants.SHOOTER_TPR);
            dashTelem.addData("actual", bread.shooter.getRawRPS() / BreadConstants.SHOOTER_TPR);
            dashTelem.addData("estimated", motor.getEstimatedVel() / BreadConstants.SHOOTER_TPR);
//            dashTelem.addData("accel", motor.getEstimatedAccel() / BreadConstants.SHOOTER_TPR);

            dashTelem.addData("output", motor.getControlOutput() / (kV * BreadConstants.SHOOTER_TPR));
            dashTelem.addData("resid", bread.shooter.getRPS() * BreadConstants.SHOOTER_TPR - motor.getEstimatedVel()  );
            dashTelem.addData("deltaTime", dt);

            dashTelem.addData("currentDrawn", motor.getCurrent());
            dashTelem.addData("estimatedResistance", (bread.drive.drive.voltageSensor.getVoltage()-initialVoltage)/motor.getCurrent());

            dashTelem.addData("volt per pow", (bread.drive.drive.voltageSensor.getVoltage()-initialVoltage)/(period/50));

            dashTelem.addData("initVolt", initialVoltage);
            dashTelem.update();
        }
    }
}