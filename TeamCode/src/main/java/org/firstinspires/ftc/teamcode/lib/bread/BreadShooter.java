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


    double alpha = 0.2;


    public double motorRPS = 0;
    public BreadShooter (DcMotorEx flywheel, double gearRatio, double ticksRatio, VoltageSensor voltageSensor) {
        this.flywheel = new PIDFMotor(flywheel, gearRatio, ticksRatio, 6000, 0.3);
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

        flywheel.rotateSpeed(BreadConstants.SHOOTER_VELOCITY);
    }

    public void spinUp (double targetVel) {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);

        this.targetVel = targetVel;

        flywheel.setTargetVelRotations(targetVel);
    }


    public void stop () {
        flywheel.setTargetVelRotations(0);
    }

    public double getRPS () {
//        return ((double) flywheelEncoder.getPositionAndVelocity().velocity) / flywheel.gearRatio;
        return (double) flywheelEncoder.getPositionAndVelocity().velocity / flywheel.tickRatio;

    }

    public void update () {
        flywheel.update(voltageSensor.getVoltage());
    }


    public boolean isAtSpeed () {

        motorRPS = getRPS();

        // five rotations per second, with our 2in radius flywheel its ~10 in/sec of exit velo
        return Math.abs (motorRPS - targetVel) < 5;

//        return true;
    }

}
