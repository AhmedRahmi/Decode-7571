package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.util.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.lib.util.MultiLUT;

public class BreadShooter {


    PIDFMotor flywheel;
    PositionableMotor auxillary;
    OverflowEncoder flywheelEncoder;

    CachingVoltageSensor voltageSensor;

    double targetVel;

    public static double Q = 300;
    public static double R = 500;
    public static double encoderTau = 0.002;
    public static double kA = 0.00014;
    public static double kI = 0.002;
    public static double kP = 0.0065;
    public static double kStatic = 0;
    public static double kV = 0.00043;
    public static double maxAcc = 2000;
    public static double maxJerk = 100000;
    public static double trajectoryTau = 0.04;






    boolean initialized = false;



    public double motorRPS = 0;
    public BreadShooter (DcMotorEx flywheel, DcMotorEx auxillary, double gearRatio, double ticksRatio, CachingVoltageSensor voltageSensor) {
        this.flywheel = new PIDFMotor(flywheel, gearRatio, ticksRatio, 6000, encoderTau, trajectoryTau, maxJerk, maxAcc, 7.5, kStatic,kV,kA);
        this.flywheel.setFeedforward(kStatic,kV,kA);
        this.flywheel.setFeedback(kP, kI);
        this.flywheel.setFilterNoises(Q,R);
        this.flywheel.initialize();

        this.auxillary = new PositionableMotor(auxillary, gearRatio, ticksRatio);

        this.voltageSensor = voltageSensor;


        this.flywheelEncoder = new OverflowEncoder(new RawEncoder(flywheel));


        this.flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        this.auxillary.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.auxillary.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }


    public PIDFMotor getFlywheel () {
        return flywheel;
    }

    public void spinUp () {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);


        this.targetVel = BreadConstants.SHOOTER_VELOCITY;

        flywheel.setTargetVelRotations(BreadConstants.SHOOTER_VELOCITY);
    }

    public void spinUp (double targetVel) {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);

        this.targetVel = targetVel;

//        flywheel.setRawTargetVel(BreadConstants.SHOOTER_VELOCITY);
        flywheel.setTargetVelRotations(targetVel);
    }


    public void stop () {
        targetVel = 0;
        flywheel.setTargetVelRotations(0);
    }

    public double getRPS () {
//        return ((double) flywheelEncoder.getPositionAndVelocity().velocity) / flywheel.gearRatio;
        return flywheel.getEstimatedVel() / flywheel.tickRatio;

    }

    public double getRawRPS () {
        return ((double) flywheelEncoder.getPositionAndVelocity().velocity) / flywheel.gearRatio;
//        return flywheel.getEstimatedVel() / flywheel.tickRatio;

    }

    public void update () {
        double input = flywheel.update(voltageSensor.getVoltage());

        if(Double.isNaN(input)) {
            return;
        }

        auxillary.setRawPower(input);
    }


    public boolean isAtSpeed () {

        motorRPS = getRPS();


        return Math.abs (motorRPS - targetVel) < 0.5;

//        return true;
    }

    public boolean isAtSpeed (double threshold) {

        motorRPS = getRPS();


        return Math.abs (motorRPS - targetVel) < threshold;

//        return true;
    }

}
