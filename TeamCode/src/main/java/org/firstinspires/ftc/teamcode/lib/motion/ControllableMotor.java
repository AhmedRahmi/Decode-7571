package org.firstinspires.ftc.teamcode.lib.motion;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.util.ExponentialSmootherDouble;
import org.firstinspires.ftc.teamcode.lib.util.JerkLimitedExponentialSmootherDouble;


// I might make a doc that documents this uwa~
public class ControllableMotor extends PositionableMotor {

    double kV;
    double kA;
    double kJ;
    double kStatic;
    double rpm;

    double rawTargetVel;
    double targetVel;
    double targetAcc;
    double targetJerk;
    double estimatedVel = 0;

    double lastUpdateTime = 0;

    double kPVel = 1;
    double kIVel = 0;


    public double modelEst = 0;



    double integral = 0;


    double controlOutput;

    double threshold;

    ElapsedTime deltaTimer;

    ExponentialSmootherDouble encoderSmoother;
    JerkLimitedExponentialSmootherDouble trajectorySmoother;

    public ControllableMotor(DcMotorEx motor, double gearRatio, double tickRatio, double rpm, double encoderTau, double trajectoryTau, double maxJerk, double maxAcc, double bangBangTheshold) {
        super(motor, gearRatio, tickRatio);

        this.rpm = rpm;

        this.deltaTimer = new ElapsedTime();

        // ts is the unit conversion factor for ticks/sec to power
        // default kPVel value is same as default kV value because of this
        // in tuning it should be a multiple of that ofc since one to one probably isnt the best

        this.kV = 1 / (tickRatio * rpm / 60);
        this.kStatic = 0;
        this.kPVel = 1 / (tickRatio * rpm / 60);


        this.estimatedVel = getRawVelocity();
        this.lastUpdateTime = deltaTimer.seconds();


        this.threshold = bangBangTheshold * tickRatio;


        encoderSmoother = new ExponentialSmootherDouble(encoderTau, true);
        trajectorySmoother = new JerkLimitedExponentialSmootherDouble(trajectoryTau,maxJerk,maxAcc);

        encoderSmoother.initialize(estimatedVel, lastUpdateTime);
        trajectorySmoother.initialize(0.0,lastUpdateTime);
    }


    public double update(double voltage) {

        double time = deltaTimer.seconds();
        double dt = time - lastUpdateTime;
        lastUpdateTime = time;

        updateTargetVel(time);
        updateVelocityEstimate(time);


        integral += (targetVel - estimatedVel) * dt;
        integral = Range.clip(integral, -0.5/kIVel, 0.5/kIVel);
        integral *= 0.9;


        double error = (targetVel - estimatedVel);

        double feedforward = Math.signum (targetVel) * kStatic + targetVel * kV + targetAcc * kA;
        double feedback = kPVel * error + kIVel * integral;

        controlOutput = feedback + feedforward;


        if (error > threshold) {
            controlOutput = 1;
        }




        controlOutput = controlOutput * voltage / 12;

        modelEst += dt * (-kV / kA * modelEst + controlOutput / kA);

        this.setRawPower (controlOutput); // voltage compensation back IG TODO: retune ts

        return controlOutput;
    }

    public void updateTargetVel (double time) {
        trajectorySmoother.update(rawTargetVel, time);
        this.targetVel = trajectorySmoother.getValue();
        this.targetAcc = trajectorySmoother.getDerivative();
        this.targetJerk = trajectorySmoother.getJerk();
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

    public void setFeedback(double kPVel, double kIVel) {

        this.kPVel = kPVel;
        this.kIVel = kIVel;
    }

    public void setFeedforward(double kStatic, double kV, double kA) {
        this.kV = kV;
        this.kStatic = kStatic;
        this.kA = kA;
    }

    public void setFeedforward(double kStatic, double kV, double kA, double kJ) {
        this.kV = kV;
        this.kStatic = kStatic;
        this.kA = kA;
        this.kJ = kJ;
    }

    public void setEncoderTau (double tau) {
        encoderSmoother.setTau(tau);
    }

    public void setTrajectoryLimits (double tau, double maxJerk, double maxAcc) {
        trajectorySmoother.setTau(tau);
        trajectorySmoother.setLimits(maxJerk, maxAcc);
    }

    public void updateVelocityEstimate(double time) {
        encoderSmoother.update(getRawVelocity(), time);
        estimatedVel = encoderSmoother.getValue();
    }

    public double getEstimatedVel() {
        return estimatedVel;
    }
    public double getEstimatedAccel() {
        return encoderSmoother.getDerivative();
    }

    public double getTargetVel() {
        return targetVel;
    }


    public double getControlOutput() {
        return controlOutput;
    }

}
