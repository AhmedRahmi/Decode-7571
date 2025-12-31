package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadIntake extends PositionableMotor {


    public BreadIntake (DcMotorEx motor, double gearRatio, double tickRatio) {
        super(motor, gearRatio, tickRatio);
    }


    public void spinUp () {
        setPower(1);
    }

    public void spinUp (double power) {
        setPower(power);
    }

    public void stop () {
        setPower(0);
    }

    public void spitOut () {
        setPower(-1);
    }





}
