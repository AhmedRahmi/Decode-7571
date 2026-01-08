package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.util.MathUtils;

public class BreadTransfer {

    Servo leftGate;
    Servo rightGate;

    NormalizedColorSensor colorSensor;

    NormalizedRGBA color;

    NormalizedRGBA greenBall = new NormalizedRGBA();
    NormalizedRGBA purpleBall = new NormalizedRGBA();

    NormalizedRGBA noBall = new NormalizedRGBA(); // bowler chucked it at his head! dangerous stuff!
    Double range = Double.POSITIVE_INFINITY;



    double ballScore = 0;
    boolean ballDetected = false;
    float colorSensorGain = 18;


    double gateOpenTime = Double.NaN;

    PositionableMotor conveyor;
    DistanceSensor rangeSensor;
    public BreadTransfer(DcMotorEx conveyor, double conveyorGearRatio, double conveyorTPR, Servo leftGate, Servo rightGate, NormalizedColorSensor colorSensor, DistanceSensor rangeSensor) {
        this.conveyor = new PositionableMotor(conveyor, conveyorGearRatio, conveyorTPR);
        this.colorSensor = colorSensor;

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

        this.colorSensor.setGain(colorSensorGain);
        this.rangeSensor = rangeSensor;
        updateColor();
        this.ballScore = color.green;
    }

    public void updateColor () {
        color = colorSensor.getNormalizedColors();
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
        conveyor.rotateSpeed(-BreadConstants.MAX_TRANSFER_SPEED);
    }

    public int passToShooter (double time) {

        if(Double.isNaN(this.gateOpenTime)) {
            this.gateOpenTime = time;
            return 0;
        }

        else if (time - this.gateOpenTime < 10) {
            stop();
            return 1;
        }


        else if (time - this.gateOpenTime < 30) {
            spinUp();
            return 2;
        }

        else if (time - this.gateOpenTime > 70) {
            stop();
            this.gateOpenTime = Double.NaN;
            return 3;
        }

        return -1;
    }

    public void cancelShot() {
        this.gateOpenTime = Double.NaN;
    }

    public boolean isShooting() {
        return !Double.isNaN(this.gateOpenTime);
    }


    public String telemLog4ColSense () {
        return "RGB: " + color.red + " " + color.green + " " + color.blue;
    }

    public void updateBallScore() {
        double pr = score(color.red, noBall.red,  purpleBall.red);
        double pg = score(color.green, noBall.green, purpleBall.green);
        double pb = score(color.blue, noBall.blue, purpleBall.blue);
        double gr = score(color.red, noBall.red,  greenBall.red);
        double gg = score(color.green, noBall.green, greenBall.green);
        double gb = score(color.blue, noBall.blue, greenBall.blue);



        ballScore = Math.max(pr + pg + pb, gr + gg + gb) * 0.33333;

        ballDetected = ballScore > 0.4;
    }


    // incomprehensible, I made it in rage but fr its just value,  bad value, target it returns 1 if at target, -1 if bad value away form target, tihi
    private double score (double v, double e, double a) {
        double d = Math.abs(e-a);
        double x = Math.abs(v-a);
        return (1-x/d);
    }

    public void updatePurple() {
        updateColor();
        this.purpleBall = this.color;
    }
    public void updateNoBall() {
        updateColor();
        this.noBall = this.color;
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
        leftGate.setPosition(BreadConstants.TRIGGER_OPEN);
        rightGate.setPosition(BreadConstants.TRIGGER_OPEN);
    }

    public void closeGate () {
        leftGate.setPosition(BreadConstants.TRIGGER_CLOSE);
        rightGate.setPosition(BreadConstants.TRIGGER_CLOSE);
    }

}
