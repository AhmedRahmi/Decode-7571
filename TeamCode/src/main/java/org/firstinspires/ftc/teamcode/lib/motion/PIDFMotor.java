package org.firstinspires.ftc.teamcode.lib.motion;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;


// I might make a doc that documents this uwa~
public class PIDFMotor extends PositionableMotor {

    double kV;
    double kA;
    double kStatic;
    double rpm;

    double rawTargetVel;
    double targetVel;
    double targetAcc;
    double estimatedVel = 0;

    double lastUpdateTime = 0;

    double kPVel = 1;

    double alpha = 0.1;

    double controlOutput;

    ElapsedTime deltaTimer;
    public PIDFMotor (DcMotorEx motor, double gearRatio, double tickRatio, double rpm, double alpha) {
        super(motor, gearRatio, tickRatio);

        this.rpm = rpm;

        this.deltaTimer = new ElapsedTime();

        // ts is the unit conversion factor for ticks/sec to power
        // default kPVel value is same as default kV value because of this
        // in tuning it should be a multiple of that ofc since one to one probably isnt the best

        this.kV = 1 / (tickRatio * rpm / 60);
        this.kStatic = 0;
        this.kPVel = 1 / (tickRatio * rpm / 60);
        this.alpha = alpha;


        this.estimatedVel = getRawVelocity();
        this.lastUpdateTime = deltaTimer.seconds();
    }


    public void update(double voltage) {

        double newTime = deltaTimer.seconds();
        double dt = newTime - lastUpdateTime;
        lastUpdateTime = newTime;

        updateTargetVel(dt);
        updateVelocityEstimate(dt);

        double feedforward = Math.signum (targetVel) * kStatic + targetVel * kV + targetAcc * kA;
        double feedback = kPVel * (targetVel - estimatedVel);


        controlOutput = feedback + feedforward;


        this.setPower (controlOutput/voltage);
    }

    public void updateTargetVel (double dt) {
        double newTargetVel = rawTargetVel;
        targetAcc = (newTargetVel - targetVel) / dt;
        targetVel = newTargetVel;
    }


    public void setRawTargetVel(double targetVel) {
        this.rawTargetVel = targetVel;
    }

    public void setTargetVelRotations(double targetVel) {
        this.rawTargetVel = targetVel * tickRatio;
    }

    public double getKV() {
        return kV;
    }

    public double getKPVel() {
        return kPVel;
    }

    public void setKPVel(double kPVel) {
        this.kPVel = kPVel;
    }

    public void setFeedforward(double kStatic, double kV, double kA) {
        this.kV = kV;
        this.kStatic = kStatic;
        this.kA = kA;
    }

    public void setAlpha (double alpha) {
        this.alpha = alpha;
    }

    public void updateVelocityEstimate(double dt) {
        double actualAlpha = 1 - Math.exp(-dt/alpha);
        estimatedVel = getRawVelocity() * actualAlpha + estimatedVel * (1-actualAlpha);
    }

    public double getEstimatedVel() {
        return estimatedVel;
    }

}
