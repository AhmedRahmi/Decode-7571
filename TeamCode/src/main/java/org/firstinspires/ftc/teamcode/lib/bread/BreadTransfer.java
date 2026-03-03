package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadTransfer {

    Servo leftGate;
    Servo rightGate;


    NormalizedRGBA greenBall = new NormalizedRGBA();
    NormalizedRGBA purpleBall = new NormalizedRGBA();

    NormalizedRGBA noBall = new NormalizedRGBA(); // bowler chucked it at his head! dangerous stuff!
    Double range = Double.POSITIVE_INFINITY;


    int loopsSinceLastRead = 0;
    int maxWaitLoops = 2;



    double ballScore = 0;
    boolean ballDetected = false;

    boolean gateOpen = false;


    double gateOpenTime = Double.NaN;

    PositionableMotor conveyor;
    DistanceSensor rangeSensor;
    public BreadTransfer(DcMotorEx conveyor, double conveyorGearRatio, double conveyorTPR, Servo leftGate, Servo rightGate, DistanceSensor rangeSensor) {
        this.conveyor = new PositionableMotor(conveyor, conveyorGearRatio, conveyorTPR);

        this.leftGate = leftGate;
        this.rightGate = rightGate;

        greenBall.red = 0.400f;
        greenBall.green = 0.830f;
        greenBall.blue = 0.671f;


        purpleBall.red = 0.431f;
        purpleBall.green = 0.799f;
        purpleBall.blue = 0.700f;

        noBall.red = 0.377f;
        noBall.green = 0.736f;
        noBall.blue = 0.613f; // do real average tuning later better false positive than negative

//        this.colorSensor.setGain(colorSensorGain);
        this.rangeSensor = rangeSensor;
        updateRangeSensor();
        this.ballScore = 0;
    }

    public void updateRangeSensor() {
        if(loopsSinceLastRead < maxWaitLoops-1) {
            loopsSinceLastRead ++;
            return;
        }

        loopsSinceLastRead = 0;

        range = rangeSensor.getDistance(DistanceUnit.INCH);
    }


    public void spinUp() {
        conveyor.rotateSpeed(BreadConstants.MAX_TRANSFER_SPEED);
    }

    public void spinUp(double power) {
        conveyor.rotateSpeed(power * BreadConstants.MAX_TRANSFER_SPEED);
    }


    public void stop () {
        conveyor.rotateSpeed(0);
    }

    public void spitOut () {
        conveyor.rotateSpeed(-BreadConstants.MAX_TRANSFER_SPEED * 0.5);
    }

    public int passToShooter (double time) {

        if(Double.isNaN(this.gateOpenTime)) {
            this.gateOpenTime = time;
            return 0;
        }

        else if (time - this.gateOpenTime < 30) {
            stop();
            return 1;
        }

        else if (time - this.gateOpenTime < 60) {
            spinUp();
            return 2;
        }


        this.gateOpenTime = Double.NaN;
        return 3;
    }

    public void cancelShot() {
        this.gateOpenTime = Double.NaN;
    }

    public boolean isShooting() {
        return !Double.isNaN(this.gateOpenTime);
    }


    public String telemLog4ColSense () {
        return "RGB: " + 0 + " " + 0 + " " + 0;
    }



    // incomprehensible, I made it in rage but fr its just value,  bad value, target it returns 1 if at target, -1 if bad value away form target, tihi
    private double score (double v, double e, double a) {
        double d = Math.abs(e-a);
        double x = Math.abs(v-a);
        return (1-x/d);
    }



    public double getBallScore () {
        return ballScore;
    }

    public boolean isBallDetected() {
        return range < BreadConstants.DETECTION_DISTANCE;
    }

    public boolean isBallDetected(double threshold) {
        return range < BreadConstants.DETECTION_DISTANCE;
    }


    public void openGate () {

        if(gateOpen) {
            return;
        }

        gateOpen = true;

        leftGate.setPosition(BreadConstants.TRIGGER_OPEN);
        rightGate.setPosition(BreadConstants.TRIGGER_OPEN);
    }

    public void closeGate () {

        if(!gateOpen) {
            return;
        }

        gateOpen = false;

        leftGate.setPosition(BreadConstants.TRIGGER_CLOSE);
        rightGate.setPosition(BreadConstants.TRIGGER_CLOSE);
    }

}
