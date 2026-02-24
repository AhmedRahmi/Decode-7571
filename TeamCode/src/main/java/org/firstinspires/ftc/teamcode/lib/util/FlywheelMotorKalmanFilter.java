package org.firstinspires.ftc.teamcode.lib.util;

public class FlywheelMotorKalmanFilter {

    double kV = 0;
    double kA = 0;
    double P = 0;


    double R = 0.1;
    double Q = 0.1;

    double x = 0;

    double lastPredictTime = 0;
    double lastUpdateTime = 0;


    double ACont = 0;
    double BCont = 0;

    double C = 1;


    public FlywheelMotorKalmanFilter (double kV, double kA, double Q, double R) {

        this.Q = Q;
        this.R = R;

        setModelParams(kV,kA);
    }

    public void initialize (double measurement, double uncertainty, double time) {
        P = uncertainty;
        x = measurement;
        lastPredictTime = time;
        lastUpdateTime = time;
    }

    public void predict(double u, double time) {
        double dt = time - lastPredictTime;
        lastPredictTime = time;




        double ADisc = Math.exp(ACont * dt); // discretize with a matrix exponential thats 1x1! so easy to do outright in this case
        double BDisc = (ADisc-1) / ACont * BCont;


        x = ADisc * x + BDisc * u;
        P = P + Q;
    }

    public void update (double z, double time) {
        double dt = time - lastUpdateTime;
        lastUpdateTime = time;

        double y = z - x;
        double K = P / (P + R);

        x = x + K * y;
        P = (1-K) * P;
    }

    public void setModelParams(double kV, double kA) {
        this.kV = kV;
        this.kA = kA;
        ACont = -this.kV/this.kA;
        BCont = 1/this.kA;
    }
    public void setNoises(double Q, double R) {
        this.Q = Q;
        this.R = R;
    }


    public double getValue () {
        return x;
    }


    public double getQ() {
        return Q;
    }

    public double getR() {
        return R;
    }
}
