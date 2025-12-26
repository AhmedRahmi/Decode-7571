package org.firstinspires.ftc.teamcode.lib.util;

public class ExponentialSmoother {

    boolean timeInvariant = true;
    double value = 0;
    double tau;
    double lastTime = 0;
    boolean initialized = false;


    public ExponentialSmoother (double tau) {
        this.tau = tau;
    }
    public ExponentialSmoother (double tau, boolean timeInvariant) {
        this(tau);
        this.timeInvariant = timeInvariant;
    }

    public void initialize (double initialValue, double time) {
        if(initialized) {
            throw new IllegalStateException("You cannot initialize the smoother twice");
        }

        value = initialValue;
        lastTime = time;

        initialized = true;
    }

    public void update (double target, double time) {

        if(!initialized) {
            throw new IllegalStateException("You cannot update smoother before initialization");
        }

        double dt = time - lastTime;

        double alpha;
        if(timeInvariant) {
            alpha = 1 - Math.exp(-dt/tau);
        } else {
            alpha = tau;
        }

        value = value * alpha + target * (1-alpha);
    }

    public double getValue() {
        if(!initialized) {
            throw new IllegalStateException("You cannot get value of smoother before initialization");
        }

        return value;
    }


    public void setTau(double tau) {
        if(!initialized) {
            throw new IllegalStateException("You cannot set the value of tau before initialization");
        }

        this.tau = tau;
    }
}
