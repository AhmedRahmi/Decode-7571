package org.firstinspires.ftc.teamcode.lib.util;

public class ExponentialSmootherDouble implements ExponentialSmoother<Double> {

    boolean timeInvariant = true;
    double value = 0;
    double derivative = 0;
    double tau;
    double lastTime = 0;
    boolean initialized = false;


    public ExponentialSmootherDouble(double tau) {
        this.tau = tau;
    }
    public ExponentialSmootherDouble(double tau, boolean timeInvariant) {
        this(tau);
        this.timeInvariant = timeInvariant;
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

        double alpha;
        if(timeInvariant) {
            alpha = 1 - Math.exp(-dt/tau);
        } else {
            alpha = tau;
        }

        derivative = ((value * (1-alpha) + target * alpha) - value)/dt;
        value = value * (1-alpha) + target * alpha;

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


    public void setTau(double tau) {
        if(!initialized) {
            throw new IllegalStateException("You cannot set the value of tau before initialization");
        }

        this.tau = tau;
    }
}
