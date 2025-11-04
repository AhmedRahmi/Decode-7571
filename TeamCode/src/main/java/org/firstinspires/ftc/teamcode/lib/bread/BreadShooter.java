package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadShooter {


    PositionableMotor flywheel;
    public BreadShooter (DcMotorEx flywheel, double gearRatio, double ticksRatio) {
        this.flywheel = new PositionableMotor(flywheel, gearRatio, ticksRatio);
    }

    public void spinUp () {
        /* TODO: make ts variable with distance */

        flywheel.setRawVelocity(BreadConstants.SHOOTER_VELOCITY);
    }

    public boolean isAtSpeed () {
        return Math.abs (flywheel.getRawVelocity() - BreadConstants.SHOOTER_VELOCITY) < 100.0;
    }

}
