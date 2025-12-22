package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.ftc.Encoder;
import com.acmerobotics.roadrunner.ftc.OverflowEncoder;
import com.acmerobotics.roadrunner.ftc.PositionVelocityPair;
import com.acmerobotics.roadrunner.ftc.RawEncoder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadShooter {


    PositionableMotor flywheel;
    OverflowEncoder flywheelEncoder;


    public double motorRPS = 0;
    public BreadShooter (DcMotorEx flywheel, double gearRatio, double ticksRatio) {
        this.flywheel = new PositionableMotor(flywheel, gearRatio, ticksRatio);

        this.flywheelEncoder = new OverflowEncoder(new RawEncoder(flywheel));


        this.flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void spinUp () {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);

        flywheel.rotateSpeed(BreadConstants.SHOOTER_VELOCITY);
    }

    public void spinUp (double targetVel) {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);

        flywheel.rotateSpeed(targetVel);
    }


    public void stop () {
        flywheel.rotateSpeed(0);
    }

    public double getRPS () {
//        return ((double) flywheelEncoder.getPositionAndVelocity().velocity) / flywheel.gearRatio;
        return (double) flywheelEncoder.getPositionAndVelocity().velocity / flywheel.tickRatio;

    }


    public boolean isAtSpeed () {

        motorRPS = getRPS();

        // five rotations per second, with our 2in radius flywheel its ~10 in/sec of exit velo
        return Math.abs (motorRPS - BreadConstants.SHOOTER_VELOCITY) < 5;

//        return true;
    }

    public boolean isAtSpeed (double targetVel) {

        motorRPS = getRPS();

        // five rotations per second, with our 2in radius flywheel its ~10 in/sec of exit velo
        return Math.abs (motorRPS - targetVel) < 5;

//        return true;
    }

}
