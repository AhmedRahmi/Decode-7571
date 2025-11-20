package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadTransfer {

    Servo leftGate;
    Servo rightGate;


    double gateOpenTime = -1;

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

    public void passToShooter (double time) {
        stop();
        openGate();

        if(this.gateOpenTime == -1) {
            this.gateOpenTime = time;
        } else if (time - this.gateOpenTime > 1_000) {
            spinUp();
        } else if (time - this.gateOpenTime > 1_500) {
            this.gateOpenTime = -1;
        }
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
