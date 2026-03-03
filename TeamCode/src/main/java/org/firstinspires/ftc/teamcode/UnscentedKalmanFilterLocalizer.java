package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Twist2d;

import org.ejml.simple.SimpleMatrix;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.NavigableMap;


public class UnscentedKalmanFilterLocalizer implements Localizer {
    // TODO: write explanaition readme in postseason, move this yapsesh

    // credit where credit is due I do owe a lot of the ideas/implementation tricks to how pedro handles
    // propagating old measurements into the estimate to make the filter work better
    // pedro's implementation in FusionLocalizer only takes a pose as a measurement, it is similar
    // to the WPILib PoseEstimator in that respect, but it is improved in that its actually properly updating K and redoing predicts
    // since I have no limelight I have to calculate the pose of the tag myself, so the
    // but in exchange for this I can use the UKF algorithm to accurately represent how the noise is
    // more dependant on angles and distance measurements noise than x, y and theta

    // of course the rolling shutter cameras are ass for this, we will switch to arducam if our season doesnt end
    // then we can get measurements on the move, for now I will probably just reject bad measurements/on the move ones

    //========================================================================

    // extraneous params, for now just camera position stuff
    public static class Params {
        public double CAM_OFFSET_HEADING = Math.PI;
        public double CAM_OFFSET_X = -9;
        public double CAM_OFFSET_Y = 0;


        public double [] Qinitial = {0.3,0.3,0.005}; // idk needs tuning
        public double [] Rinitial = {2,2,0.03};
    }

    public static Params PARAMS = new Params();

    public interface DetectionCollector {
        AprilTagDetection get ();
    }

    public DetectionCollector detectionCollector;

    // some stuff
    Localizer deadReckoning;

    // kalman filter params
    private SimpleMatrix x;
    private SimpleMatrix P;
    private SimpleMatrix Q;
    private SimpleMatrix R;

    // history stuff for accounting for time delays in sensors
    // we do some projecting stuff so we dont technically have to store a lot of things
    // makes more efficient so we dont have to do full reupdates
    private NavigableMap<Long, SimpleMatrix> uMap;
    private SimpleMatrix lastUpdatedP;
    private long lastUpdateTime; // remember you idiot you have to use acquisition time NOT the time you ran the update time

    // stored pose to compute u vector
    private Pose2d lastUpdatePose;

    private long lastPredictTime;

    public UnscentedKalmanFilterLocalizer (Localizer deadReckoning) {
        this.deadReckoning = deadReckoning;

        lastUpdatePose = deadReckoning.getPose();


        x = new SimpleMatrix(new double[] {
                lastUpdatePose.position.x,
                lastUpdatePose.position.y,
                lastUpdatePose.heading.toDouble()
        });


        Q = SimpleMatrix.diag(PARAMS.Qinitial);
        R = SimpleMatrix.diag(PARAMS.Rinitial);

        P = Q.copy();  // this isnt quite great but its alr for now


        lastPredictTime = System.nanoTime();
        lastUpdateTime = System.nanoTime();
    }

    @Override
    public void setPose(Pose2d pose) {
        deadReckoning.setPose(pose);

        x = new SimpleMatrix(new double[] {
                pose.position.x,
                pose.position.y,
                pose.heading.toDouble()
        });

        P = Q.copy(); // idrk either this just passes vibe check
    }

    public void setPose(Pose2d pose, double[] variances) {
        deadReckoning.setPose(pose);

        x = new SimpleMatrix(new double[] {
                pose.position.x,
                pose.position.y,
                pose.heading.toDouble()
        });

        // I have no fkn clue about any situation where I could reset
        // position of the bot and somehow have a covariance to my uncertainty
        P = SimpleMatrix.diag(variances);
    }

    @Override
    public Pose2d getPose() {
        return new Pose2d(
                x.get(0),
                x.get(1),
                x.get(2)
        );
    }

    @Override
    public PoseVelocity2d update() {
        PoseVelocity2d vel = deadReckoning.update();
        Pose2d pose = deadReckoning.getPose();

        long currTime = System.nanoTime();
        double deltaTimePredict = (currTime - lastPredictTime) / 1e9;
        lastPredictTime = currTime;


        // PREDICT

        SimpleMatrix u = new SimpleMatrix(new double [] {
                pose.position.x - lastUpdatePose.position.x,
                pose.position.y - lastUpdatePose.position.y,
                pose.heading.toDouble() - lastUpdatePose.heading.toDouble(),
        });

        x = x.plus(u); // its fine to use a sensor as a control input, so think of this as Fx + Bu where F=0 and B = I3x3
        P = P.plus(Q.scale(deltaTimePredict)); // this is an exact integration, idk why tf it took me so long to figure that out


        uMap.put(currTime, u);


        // UPDATE

        AprilTagDetection tag = detectionCollector.get();
        long updateTime = tag.frameAcquisitionNanoTime;




        return vel;
    }
}
