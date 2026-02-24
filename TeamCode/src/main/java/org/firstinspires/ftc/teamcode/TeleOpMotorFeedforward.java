package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Time;

public class TeleOpMotorFeedforward {

    double tolerance;
    MotorFeedforward feedforward;
    public TeleOpMotorFeedforward (MotorFeedforward feedforward, double tolerance) {
        this.feedforward = feedforward;
        this.tolerance = tolerance;
    }

    public double compute (double vel, double acc) {
        if(Math.abs(vel) < tolerance) {
            return 0;
        }

        return feedforward.kS * smoothSign(vel) + feedforward.kV * vel + feedforward.kA * acc;
    }


    private double smoothSign(double vel) {
        return 2 * Math.atan(3 * vel) / Math.PI;
    }
    public double compute(DualNum<Time> vel) {
        return compute(vel.get(0), vel.get(1));
    }
}
