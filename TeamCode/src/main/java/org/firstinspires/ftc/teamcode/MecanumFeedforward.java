package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Time;

public class MecanumFeedforward {

    double tolerance;

    WheelFeedforward frontRight;
    WheelFeedforward frontLeft;
    WheelFeedforward backRight;
    WheelFeedforward backLeft;

    double trackWidth; // ok so ts is actually effective trackwidth given wheelbase, theres a nice diagram somewhere in the RR comments
    double lateralRatio;


    public static class WheelFeedforward {

        private final MotorFeedforward forward;
        private final MotorFeedforward lateral;
        private final MotorFeedforward angular;

        public WheelFeedforward (MotorFeedforward forward, MotorFeedforward lateral, MotorFeedforward angular) {
            this.forward = forward;
            this.lateral = lateral;
            this.angular = angular;
        }

        public WheelFeedforward (MotorFeedforward universal) {
            this.forward = universal;
            this.lateral = universal;
            this.angular = universal;
        }


        public double compute (double fvel, double facc, double lvel, double lacc, double avel, double aacc) {
            return this.forward.compute(fvel, facc) +
                   this.angular.compute(lvel, lacc) +
                   this.lateral.compute(avel, aacc);
        }

        public double compute(DualNum<Time> fvel, DualNum<Time> lvel, DualNum<Time> avel) {
            return compute(
                    fvel.get(0), fvel.get(1),
                    lvel.get(0), lvel.get(1),
                    avel.get(0), avel.get(1)
            );
        }

    }


    public class DrivetrainPowers {
        public double frontLeft;
        public double frontRight;
        public double backLeft;
        public double backRight;
        public DrivetrainPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
            this.frontLeft = frontLeft;
            this.frontRight = frontRight;
            this.backLeft = backLeft;
            this.backRight = backRight;
        }
    }

    public MecanumFeedforward(MotorFeedforward feedforward, double trackWidth, double lateralRatio, double tolerance) {

        frontLeft = new WheelFeedforward(feedforward);
        frontRight = new WheelFeedforward(feedforward);
        backLeft = new WheelFeedforward(feedforward);
        backRight = new WheelFeedforward(feedforward);


        this.trackWidth = trackWidth;
        this.lateralRatio = lateralRatio;

        this.tolerance = tolerance;
    }

    public MecanumFeedforward(
            MotorFeedforward forward, MotorFeedforward lateral, MotorFeedforward angular,
            double trackWidth, double lateralRatio, double tolerance) {

        frontLeft = new WheelFeedforward(forward, lateral, angular);
        frontRight = new WheelFeedforward(forward, lateral, angular);
        backLeft = new WheelFeedforward(forward, lateral, angular);
        backRight = new WheelFeedforward(forward, lateral, angular);


        this.trackWidth = trackWidth;
        this.lateralRatio = lateralRatio;


        this.tolerance = tolerance;
    }

    public MecanumFeedforward(
            MotorFeedforward forwardFrontLeft, MotorFeedforward lateralFrontLeft, MotorFeedforward angularFrontLeft,
            MotorFeedforward forwardFrontRight, MotorFeedforward lateralFrontRight, MotorFeedforward angularFrontRight,
            MotorFeedforward forwardBackLeft, MotorFeedforward lateralBackLeft, MotorFeedforward angularBackLeft,
            MotorFeedforward forwardBackRight, MotorFeedforward lateralBackRight, MotorFeedforward angularBackRight,

            double trackWidth, double lateralRatio, double tolerance) {

        frontLeft = new WheelFeedforward(forwardFrontLeft, lateralFrontLeft, angularFrontLeft);
        frontRight = new WheelFeedforward(forwardFrontRight, lateralFrontRight, angularFrontRight);
        backLeft = new WheelFeedforward(forwardBackLeft, lateralBackLeft, angularBackLeft);
        backRight = new WheelFeedforward(forwardBackRight, lateralBackRight, angularBackRight);


        this.trackWidth = trackWidth;
        this.lateralRatio = lateralRatio;

        this.tolerance = tolerance;
    }

    public DrivetrainPowers compute (PoseVelocity2dDual<Time> vel) {
        double frontLeftPower = frontLeft.compute(
                vel.linearVel.x,
                vel.linearVel.y.times(lateralRatio).unaryMinus(),
                vel.angVel.times(trackWidth).unaryMinus()
        );

        double frontRightPower = frontLeft.compute(
                vel.linearVel.x,
                vel.linearVel.y.times(lateralRatio),
                vel.angVel.times(trackWidth)
        );

        double backLeftPower = frontLeft.compute(
                vel.linearVel.x,
                vel.linearVel.y.times(lateralRatio),
                vel.angVel.times(trackWidth).unaryMinus()
        );

        double backRightPower = frontLeft.compute(
                vel.linearVel.x,
                vel.linearVel.y.times(lateralRatio).unaryMinus(),
                vel.angVel.times(trackWidth)
        );

        return new DrivetrainPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }
}
