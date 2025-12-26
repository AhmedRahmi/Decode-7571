package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadTransfer {

    Servo leftGate;
    Servo rightGate;

    NormalizedColorSensor colorSensor;

    NormalizedRGBA color;

    double ballScore = 0;
    boolean ballDetected = false;
    double alpha = 0.01;

    float colorSensorGain = 10;


    double gateOpenTime = Double.NaN;

    PositionableMotor conveyor;


    public BreadTransfer(DcMotorEx conveyor, double conveyorGearRatio, double conveyorTPR, Servo leftGate, Servo rightGate, NormalizedColorSensor colorSensor) {
        this.conveyor = new PositionableMotor(conveyor, conveyorGearRatio, conveyorTPR);
        this.colorSensor = colorSensor;

        this.leftGate = leftGate;
        this.rightGate = rightGate;

        this.colorSensor.setGain(colorSensorGain);
        updateColor();
        this.ballScore = color.green;
    }

    public void updateColor () {
        color = colorSensor.getNormalizedColors();
    }


    public void spinUp() {
        conveyor.setPower(1);
    }

    public void spinUp(double power) {
        conveyor.setPower(power);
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

        if(Double.isNaN(this.gateOpenTime)) {
            this.gateOpenTime = time;
        } else if (time - this.gateOpenTime > 10) {


            if(!isBallDetected()) {
                spinUp(BreadConstants.CONVEYOR_SLOW);
            } else {
                spinUp(1);
            }
        } else if (time - this.gateOpenTime > 60) {
            stop();
            this.gateOpenTime = Double.NaN;
        }
    }

    public void cancelShot() {
        this.gateOpenTime = Double.NaN;
    }


    public String telemLog4ColSense () {
        return "RGB: " + color.red + " " + color.green + " " + color.blue;
    }

    public void updateBallScore() {
        if(color.green - ballScore > 0.02) {
            ballDetected = true;
            return;
        } else {
            ballDetected = false;
        }


        ballScore = (1 - alpha) * ballScore + alpha * color.green;
        ballScore = Math.min(ballScore, 0.41);
    }

    public double getBallScore () {
        return ballScore;
    }

    public boolean isBallDetected() {
        return ballDetected;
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
