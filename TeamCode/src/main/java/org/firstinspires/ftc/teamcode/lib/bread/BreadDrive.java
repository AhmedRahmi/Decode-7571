package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.roadrunner.DualNum;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.PoseVelocity2dDual;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Vector2dDual;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.util.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.lib.util.JerkLimitedExponentialSmootherDouble;

public class BreadDrive {

    ;
    private Pose2d desiredMovement;
    private Vector2d poseOffset;
    public MecanumDrive drive;
    public BNO055IMU imu;

    CachingVoltageSensor voltageSensor;

    private double lastTime;

    public double effectiveDist;

    private double currentForwardVel = 0;
    private double currentLateralVel = 0;
    private double currentAngularVel = 0;

    public double lastErrorRadians;

    private Pose2d currentPose = null;


    private double targetForwardVel = 0;
    private double targetLateralVel = 0;
    private double targetAngularVel = 0;


    private double lastTargetUpdate = 0;




    private ElapsedTime deltaTimer;

    private JerkLimitedExponentialSmootherDouble xSmoother;
    private JerkLimitedExponentialSmootherDouble ySmoother;
    private JerkLimitedExponentialSmootherDouble headingSmoother;


    public BreadDrive(HardwareMap hardwareMap, CachingVoltageSensor voltageSensor){
        this.drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        this.voltageSensor = voltageSensor;

        this.xSmoother = new JerkLimitedExponentialSmootherDouble(
                BreadConstants.FORWARD_TAU,
                BreadConstants.MAX_FORWARD_JERK/BreadConstants.MAX_FORWARD_VEL,
                BreadConstants.MAX_FORWARD_ACC/BreadConstants.MAX_FORWARD_VEL,
                BreadConstants.MAX_FORWARD_DEC/BreadConstants.MAX_FORWARD_VEL
        );

        this.ySmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.LATERAL_TAU,
                BreadConstants.MAX_LATERAL_JERK/BreadConstants.MAX_LATERAL_VEL,
                BreadConstants.MAX_LATERAL_ACC/BreadConstants.MAX_LATERAL_VEL,
                BreadConstants.MAX_LATERAL_DEC/BreadConstants.MAX_LATERAL_VEL
        );

        this.headingSmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.ANGULAR_TAU,
                BreadConstants.MAX_ANGULAR_JERK/BreadConstants.MAX_ANGULAR_VEL,
                BreadConstants.MAX_ANGULAR_ACC/BreadConstants.MAX_ANGULAR_VEL
        );

        deltaTimer = new ElapsedTime();
        lastTime = deltaTimer.seconds();

        xSmoother.initialize(0.0, lastTargetUpdate);
        ySmoother.initialize(0.0, lastTargetUpdate);
        headingSmoother.initialize(0.0, lastTargetUpdate);
    }

    public BreadDrive(HardwareMap hardwareMap, CachingVoltageSensor voltageSensor, MecanumDrive drive){
        this.drive = drive;

        this.voltageSensor = voltageSensor;

        this.xSmoother = new JerkLimitedExponentialSmootherDouble(
                BreadConstants.FORWARD_TAU,
                BreadConstants.MAX_FORWARD_JERK/BreadConstants.MAX_FORWARD_VEL,
                BreadConstants.MAX_FORWARD_ACC/BreadConstants.MAX_FORWARD_VEL,
                BreadConstants.MAX_FORWARD_DEC/BreadConstants.MAX_FORWARD_VEL
        );

        this.ySmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.LATERAL_TAU,
                BreadConstants.MAX_LATERAL_JERK/BreadConstants.MAX_LATERAL_VEL,
                BreadConstants.MAX_LATERAL_ACC/BreadConstants.MAX_LATERAL_VEL,
                BreadConstants.MAX_LATERAL_DEC/BreadConstants.MAX_LATERAL_VEL
        );

        this.headingSmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.ANGULAR_TAU,
                BreadConstants.MAX_ANGULAR_JERK/BreadConstants.MAX_ANGULAR_VEL,
                BreadConstants.MAX_ANGULAR_ACC/BreadConstants.MAX_ANGULAR_VEL
        );

        deltaTimer = new ElapsedTime();
        lastTime = deltaTimer.seconds();

        xSmoother.initialize(0.0, lastTargetUpdate);
        ySmoother.initialize(0.0, lastTargetUpdate);
        headingSmoother.initialize(0.0, lastTargetUpdate);
    }

    public MecanumDrive getDrive(){
        return drive;
    }


    public void setPowers(double v, double v1, double v2, double v3){
        this.drive.setMotorPowers(v, v1, v2, v3);
    }

    public double[] getSmootherData () {
        return new double[] {
                xSmoother.getValue(),
                xSmoother.getDerivative(),
                ySmoother.getValue(),
                ySmoother.getDerivative(),
                headingSmoother.getValue(),
                headingSmoother.getDerivative()
        };
    }

    public double getHeadingCorrection (Pose2d actualPose, Pose2d goalPose, PoseVelocity2d actualVel) {
        Vector2d difference = goalPose.position.minus(actualPose.position);


        Rotation2d goalHeading = Rotation2d.fromDouble(Math.atan2(difference.y, difference.x));
        Rotation2d actualHeading = actualPose.heading.plus(Math.PI);
        PoseVelocity2d goalRelativeVelocity = goalHeading.inverse().times(actualPose.heading.times(actualVel));

        double[] trajectory = BreadBallistics.getEffectiveTrajectoryAtSpeed(difference.norm(), -goalRelativeVelocity.linearVel.x);
        double flightTime = trajectory[1];
        effectiveDist = trajectory[0];

        double ballVelo = difference.norm()/flightTime; // I think its this instead of effective since this is real distance over time, not ref frame stuff


        double leadAngle = Math.atan2(-goalRelativeVelocity.linearVel.y, ballVelo);
        Rotation2d targetHeading = goalHeading.plus(leadAngle);

        effectiveDist = effectiveDist / Math.cos(leadAngle);

        double errorRadians = actualHeading.minus(targetHeading);

        double time = deltaTimer.seconds();
        double dt = (time - lastTime);
        double errorDeriv = (errorRadians - lastErrorRadians) / dt;

        if(dt > 0.1) {
            errorDeriv = 0;
        }

        lastTime = time;
        lastErrorRadians = errorRadians;

        Rotation2d error = Rotation2d.fromDouble(errorRadians);



        double movementTrackingInput = -goalRelativeVelocity.linearVel.y / difference.norm();



        return errorRadians * BreadConstants.KP_ANGULAR_POS + errorDeriv * BreadConstants.KD_ANGULAR_POS + movementTrackingInput;
    }

    public double getSpeedDriveCorrection (Pose2d actualPose, double gyroOffset, double forward, double strafe) {


        double speed = Math.hypot(forward, strafe);


        if(speed < BreadConstants.MIN_TURN_TOWARDS_SPEED) {
            return 0;
        }


        Vector2d targetVel = new Vector2d(forward, -strafe);
        Rotation2d targetHeading = targetVel.angleCast();
        targetHeading = targetHeading.plus(gyroOffset);

        Rotation2d actualHeading = actualPose.heading;
        Rotation2d actualHeadingBackwards = actualPose.heading.plus(Math.PI);

        double errorRadians = actualHeading.minus(targetHeading);
        double errorRadiansBackwards = actualHeadingBackwards.minus(targetHeading);


        if(Math.abs(errorRadiansBackwards) < Math.abs(errorRadians)) {
            errorRadians = errorRadiansBackwards;
        }



        Rotation2d error = Rotation2d.fromDouble(errorRadians);


        return errorRadians * BreadConstants.KP_ANGULAR_POS ;
    }


    public double[] roadrunnerPIDFOD (Pose2d actualPose, PoseVelocity2d actualVel, double gyroOffset, double forward, double strafe, double rotate, boolean usePositionalPID) {
        double time = deltaTimer.seconds();

        xSmoother.update(forward, time);
        ySmoother.update(-strafe, time);


        if(usePositionalPID) {
            headingSmoother.setValue(-rotate/BreadConstants.MAX_ANGULAR_VEL, time);
        } else {
            headingSmoother.update(-rotate, time);
        }
        double forwardVel = BreadConstants.MAX_FORWARD_VEL * xSmoother.getValue();
        double forwardAcc = BreadConstants.MAX_FORWARD_VEL * xSmoother.getDerivative();
        double lateralVel = BreadConstants.MAX_LATERAL_VEL * ySmoother.getValue();
        double lateralAcc = BreadConstants.MAX_LATERAL_VEL * ySmoother.getDerivative();
        double angularVel = BreadConstants.MAX_ANGULAR_VEL * headingSmoother.getValue();
        double angularAcc = BreadConstants.MAX_ANGULAR_VEL * headingSmoother.getDerivative();

        PoseVelocity2dDual<Time> targetVel = new PoseVelocity2dDual<Time>(
                new Vector2dDual<Time>(
                        new DualNum<Time>(new double[] {forwardVel, forwardAcc}),
                        new DualNum<Time>(new double[] {lateralVel, lateralAcc})
                ),
                new DualNum<Time>(new double[] {angularVel, angularAcc})
        );

        // adjusts for selected zero point
        Pose2d zeroedHeadingPose = new Pose2d(
                new Vector2d(0,0),
                Rotation2d.exp(gyroOffset).inverse()
        );

        actualPose = zeroedHeadingPose.times(actualPose);
//        actualVel = zeroedHeadingPose.times(actualVel);


        double voltage = voltageSensor.getVoltage();

        return drive.updateTeleOpVelocityControl(targetVel,actualVel,actualPose,BreadConstants.KP_FORWARD_VEL, BreadConstants.KP_LATERAL_VEL, BreadConstants.KP_ANGULAR_VEL, voltage);
    }

}
