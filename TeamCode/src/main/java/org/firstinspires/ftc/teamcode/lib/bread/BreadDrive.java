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
import org.firstinspires.ftc.teamcode.lib.util.JerkLimitedExponentialSmootherDouble;

public class BreadDrive {

    ;
    private Pose2d desiredMovement;
    private Vector2d poseOffset;
    public MecanumDrive drive;
    public BNO055IMU imu;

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


    public BreadDrive(HardwareMap hardwareMap){
        this.drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        this.xSmoother = new JerkLimitedExponentialSmootherDouble(
                BreadConstants.FORWARD_TAU,
                BreadConstants.MAX_FORWARD_JERK/BreadConstants.MAX_FORWARD_VEL,
                BreadConstants.MAX_FORWARD_ACC/BreadConstants.MAX_FORWARD_VEL
        );

        this.ySmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.LATERAL_TAU,
                BreadConstants.MAX_LATERAL_JERK/BreadConstants.MAX_LATERAL_VEL,
                BreadConstants.MAX_LATERAL_ACC/BreadConstants.MAX_LATERAL_VEL
        );

        this.headingSmoother = new JerkLimitedExponentialSmootherDouble(BreadConstants.ANGULAR_TAU,
                BreadConstants.MAX_ANGULAR_JERK/BreadConstants.MAX_ANGULAR_VEL,
                BreadConstants.MAX_ANGULAR_ACC/BreadConstants.MAX_ANGULAR_VEL
        );

        deltaTimer = new ElapsedTime();
        lastTargetUpdate = deltaTimer.seconds();

        xSmoother.initialize(0.0, lastTargetUpdate);
        ySmoother.initialize(0.0, lastTargetUpdate);
        headingSmoother.initialize(0.0, lastTargetUpdate);
    }

    public void initGyro(BNO055IMU IMU){
        imu = IMU;

        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
        parameters.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu.initialize(parameters);

    }
    public void initGyro(){
        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
        parameters.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        imu.initialize(parameters);
    }

    public MecanumDrive getDrive(){
        return drive;
    }

    public void roadRunnerDriveFieldOriented(double forward, double strafe, double rotate) {
        drive.setDrivePowers(
                new PoseVelocity2d(
                        new Vector2d(
                                forward,
                                strafe
                        ),
                        rotate
                )
        );
    }
    public void noRoadRunnerDriveFieldOriented(double forward, double strafe, double rotate){
         double fl = forward + strafe + rotate;
         double fr = forward - strafe - rotate;
         double bl = forward - strafe + rotate;
         double br = forward + strafe - rotate;
         drive.setMotorPowers(fl, bl, br, fr);
    }

    public void setPowers(double v, double v1, double v2, double v3){
        this.drive.setMotorPowers(v, v1, v2, v3);
    }




    public void updateController () {
        PoseVelocity2d currentVel = drive.updatePoseEstimate();

        currentPose = drive.localizer.getPose();


        currentForwardVel = currentVel.linearVel.x;
        currentLateralVel = currentVel.linearVel.y;
        currentAngularVel = currentVel.angVel;


        double forward = BreadConstants.KP_FORWARD_VEL * (targetForwardVel - currentForwardVel);
        double strafe = BreadConstants.KP_LATERAL_VEL * (targetLateralVel - currentLateralVel);
        double turn = BreadConstants.KP_ANGULAR_VEL * (targetAngularVel - currentAngularVel);


        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(forward, strafe),
                turn
        ));

    }


    public void setTargetVelocity (double forward, double strafe, double turn) {
        // convert stick input to velocity target
        forward *= BreadConstants.MAX_FORWARD_VEL;
        strafe *= BreadConstants.MAX_LATERAL_VEL;
        turn *= BreadConstants.MAX_ANGULAR_VEL;

        // follow max acceleration limits
        double currentTime = deltaTimer.seconds();

        double dt = (currentTime - lastTargetUpdate);

        double forwardAcceleration = (forward - targetForwardVel) / dt;
        double lateralAcceleration = (strafe - targetLateralVel) / dt;
        double angularAcceleration = (turn - targetAngularVel) / dt;

        targetForwardVel += dt * Range.clip(forwardAcceleration, -BreadConstants.MAX_FORWARD_ACC, BreadConstants.MAX_FORWARD_ACC);
        targetLateralVel += dt * Range.clip(lateralAcceleration, -BreadConstants.MAX_LATERAL_ACC, BreadConstants.MAX_LATERAL_ACC);
        targetAngularVel += dt * Range.clip(angularAcceleration, -BreadConstants.MAX_ANGULAR_ACC, BreadConstants.MAX_ANGULAR_ACC);

        lastTargetUpdate = currentTime;
    }

    public void vanilaFOD (double robotYaw, double gyroOffset, double forward, double strafe, double rotate) {


        double temp = strafe * Math.cos(robotYaw - gyroOffset) + forward * Math.sin(robotYaw - gyroOffset);
        forward = -strafe * Math.sin(robotYaw - gyroOffset) + forward * Math.cos(robotYaw - gyroOffset);
        strafe = temp;

        this.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);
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

    public double getHeadingCorrection (Pose2d actualPose, Pose2d goalPose, PoseVelocity2d actualVel, double dt) {
        Vector2d difference = goalPose.position.minus(actualPose.position);


        Rotation2d goalHeading = Rotation2d.fromDouble(Math.atan2(difference.y, difference.x));
        Rotation2d actualHeading = actualPose.heading.plus(Math.PI);
        PoseVelocity2d goalRelativeVelocity = goalHeading.inverse().times(actualPose.heading.times(actualVel));

        double[] trajectory = BreadBallistics.getEffectiveTrajectoryAtSpeed(difference.norm(), -goalRelativeVelocity.linearVel.x);
        double flightTime = trajectory[1];
        effectiveDist = trajectory[0];

        double ballVelo = difference.norm()/flightTime; // I think its this instead of effective since thisis real distance over time, not ref frame stuff

        Rotation2d targetHeading = goalHeading.plus(
                Math.asin(-goalRelativeVelocity.linearVel.y/ballVelo)
        );

        double errorRadians = actualHeading.minus(targetHeading);

        double errorDeriv = (errorRadians - lastErrorRadians) / dt;
        lastErrorRadians = errorRadians;

        Rotation2d error = Rotation2d.fromDouble(errorRadians);



        double movementFeedforward = -goalRelativeVelocity.linearVel.y / difference.norm();



        return Math.signum(errorRadians) * Math.sqrt(Math.abs(errorRadians)) * BreadConstants.KP_ANGULAR_POS + errorDeriv * BreadConstants.KD_ANGULAR_POS + movementFeedforward;
    }


    public void roadrunnerPIDFOD (Pose2d actualPose, PoseVelocity2d actualVel, double gyroOffset, double forward, double strafe, double rotate, boolean useHeadingPositionalPID) {
        double time = deltaTimer.seconds();

        xSmoother.update(forward, time);
        ySmoother.update(-strafe, time);


        if(useHeadingPositionalPID) {
            headingSmoother.update(-rotate/BreadConstants.MAX_ANGULAR_VEL, time);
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

        drive.updateTeleOpVelocityControl(targetVel,actualVel,actualPose,BreadConstants.KP_FORWARD_VEL, BreadConstants.KP_LATERAL_VEL, BreadConstants.KP_ANGULAR_VEL);
    }

}
