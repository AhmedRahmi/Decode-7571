package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadShooter {


    PIDFMotor flywheel;
    OverflowEncoder flywheelEncoder;

    double targetVel;

    VoltageSensor voltageSensor;


    public static double encoderTau = 0.01;
    public static double kA = 0.0006;
    public static double kP = 0.0035;
    public static double kStatic = 0.006;
    public static double kV = 0.0052;
    public static double maxAcc = 1000;
    public static double maxJerk = 7000;
    public static double trajectoryTau = 0.35;


    public double motorRPS = 0;
    public BreadShooter (DcMotorEx flywheel, double gearRatio, double ticksRatio, VoltageSensor voltageSensor) {
        this.flywheel = new PIDFMotor(flywheel, gearRatio, ticksRatio, 6000, encoderTau, trajectoryTau, maxJerk, maxAcc);
        this.flywheel.setFeedforward(kStatic,kV,kA);
        this.flywheel.setKPVel(kP);
        this.voltageSensor = voltageSensor;


        this.flywheelEncoder = new OverflowEncoder(new RawEncoder(flywheel));


        this.flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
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
        flywheel.setTargetVelRotations(0);
    }

    public double getRPS () {
//        return ((double) flywheelEncoder.getPositionAndVelocity().velocity) / flywheel.gearRatio;
        return (double) flywheelEncoder.getPositionAndVelocity().velocity / flywheel.tickRatio;

    }

    public void update () { flywheel.update(voltageSensor.getVoltage()); }


    public boolean isAtSpeed () {

        motorRPS = getRPS();


        return Math.abs (motorRPS - targetVel) < 2.5;

//        return true;
    }

}
