package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadShooter {


    PositionableMotor flywheel;
    public BreadShooter (DcMotorEx flywheel, float gearRatio, float ticksRatio) {
        this.flywheel = new PositionableMotor(flywheel, gearRatio, ticksRatio);
    }

    public void spinUp () {
        /* TODO: make ts variable with distance */

        flywheel.setRawVelocity(BreadConstants.SPINTAKE_VELOCITY);
    }

    public boolean isAtSpeed () {
        return Math.abs (flywheel.getRawVelocity() - BreadConstants.SPINTAKE_VELOCITY) < 100.0;
    }

}
