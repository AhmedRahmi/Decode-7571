package org.firstinspires.ftc.teamcode.lib.util;

import com.qualcomm.robotcore.util.Range;

public class JerkLimitedExponentialSmootherDouble implements ExponentialSmoother<Double> {
    double value = 0;
    double derivative = 0;
    double jerk;
    double tau;
    double maxJerk;
    double maxAcc;
    double minJerk;
    double lastTime = 0;
    boolean initialized = false;


    public JerkLimitedExponentialSmootherDouble(double tau, double maxJerk, double maxAcc) {
        this.maxJerk = maxJerk;
        this.minJerk = minJerk;
        this.maxAcc = maxAcc;
        this.tau = tau;
    }

    public void initialize (Double initialValue, double time) {
        if(initialized) {
            throw new IllegalStateException("You cannot initialize the smoother twice");
        }

        value = initialValue;
        lastTime = time;

        initialized = true;
    }

    public void update (Double target, double time) {

        if(!initialized) {
            throw new IllegalStateException("You cannot update smoother before initialization");
        }

        double dt = time - lastTime;
        lastTime = time;

        double alpha = 1 - Math.exp(-dt/tau);

        double newDerivative = Range.clip(((value * (1-alpha) + target * alpha) - value)/dt, -maxAcc, +maxAcc);

        jerk = (newDerivative - derivative) / dt;

        if(Math.abs(jerk) > maxJerk) {
            newDerivative = derivative + maxJerk * Math.signum(jerk) * dt;
        }

        derivative = newDerivative;
        value += derivative * dt;

    }

    public Double getValue() {
        if(!initialized) {
            throw new IllegalStateException("You cannot get the value of the smoother before initialization");
        }

        return value;
    }

    public Double getDerivative () {
        if(!initialized) {
            throw new IllegalStateException("You cannot get the derivative of the value of the smoother before initialization");
        }

        return derivative;
    }

    public double getJerk () {
        if(!initialized) {
            throw new IllegalStateException("You cannot get the second derivative of the value of the smoother before initialization");
        }

        return jerk;
    }


    public void setTau(double tau) {
        if(!initialized) {
            throw new IllegalStateException("You cannot set the value of tau before initialization");
        }

        this.tau = tau;
    }

    public void setLimits(double maxJerk, double maxAcc) {
        if(!initialized) {
            throw new IllegalStateException("You cannot set the value of tau before initialization");
        }

        this.maxAcc = maxAcc;
        this.maxJerk = maxJerk;
    }
}
