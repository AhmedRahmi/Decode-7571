package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadTransfer {

    Servo leftGate;
    Servo rightGate;

    PositionableMotor conveyor;

    public BreadTransfer(DcMotorEx conveyor, double conveyorGearRatio, double conveyorTPR, Servo leftGate, Servo rightGate) {
        this.conveyor = new PositionableMotor(conveyor, conveyorGearRatio, conveyorTPR);

        this.leftGate = leftGate;
        this.rightGate = rightGate;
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
        openGate();
    }


    public void openGate () {
        leftGate.setPosition(BreadConstants.TRIGGER_OPEN);
        rightGate.setPosition(BreadConstants.TRIGGER_OPEN);
    }

    public void closeGate () {
        leftGate.setPosition(BreadConstants.TRIGGER_CLOSE);
        rightGate.setPosition(BreadConstants.TRIGGER_CLOSE);
    }

}
