package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadTransfer {

    Servo trigger;
    PositionableMotor conveyor;

    public BreadTransfer(DcMotorEx conveyor, double conveyorGearRatio, double conveyorTPR, Servo trigger) {
        this.conveyor = new PositionableMotor(conveyor, conveyorGearRatio, conveyorTPR);

//        this.trigger = trigger;
    }


    public void spinUp() {
        conveyor.setPower(1);
    }

    public void stop () {
        conveyor.setPower(0);
    }

    public void spitOut () {
        conveyor.setPower(-1);
    }

    public void passToShooter () {
        spinUp();
//        openTrigger();
    }


//    public void openTrigger () {
//        trigger.setPosition(BreadConstants.TRIGGER_OPEN);
//    }

//    public void closeTrigger () {
//        trigger.setPosition(BreadConstants.TRIGGER_CLOSE);
//    }

}
