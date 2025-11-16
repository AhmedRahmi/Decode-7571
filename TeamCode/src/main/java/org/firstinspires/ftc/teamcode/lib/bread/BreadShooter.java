package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadShooter {


    PositionableMotor flywheel;
    public BreadShooter (DcMotorEx flywheel, double gearRatio, double ticksRatio) {
        this.flywheel = new PositionableMotor(flywheel, gearRatio, ticksRatio);

        this.flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void spinUp () {
        /* TODO: make ts variable with distance */

//        flywheel.setPower(1.0);

        flywheel.rotateSpeed(BreadConstants.SHOOTER_VELOCITY);
    }

    public void stop () {
        flywheel.rotateSpeed(0);
    }

    public boolean isAtSpeed () {
        // five rotations per second, with our 2in radius flywheel its ~10 in/sec of exit velo
        return Math.abs (flywheel.getVelocityRotations() - BreadConstants.SHOOTER_VELOCITY) < 5;
    }

}
