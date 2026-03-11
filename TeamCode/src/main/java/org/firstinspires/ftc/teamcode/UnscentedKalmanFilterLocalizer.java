package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Twist2d;

import org.ejml.simple.SimpleMatrix;
import org.firstinspires.ftc.teamcode.lib.util.MathUtils;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;


public class UnscentedKalmanFilterLocalizer implements Localizer {
    // TODO: write explanaition readme in postseason, move this yapsesh

    // credit where credit is due I do owe a lot of the ideas/implementation tricks to how pedro handles
    // propagating old measurements into the estimate to make the filter work better
    // like literally most of it lmao, props davis baron or whoever is to be credited for that,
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


        public double alpha = 0.5;
        public double kappa = 0; // (3-n) so thats zero
        public double beta = 2;
    }

    public static Params PARAMS = new Params();

    public interface DetectionCollector {
        AprilTagDetection get ();
    }

    public class StateCovariancePair {
        public SimpleMatrix x;
        public SimpleMatrix P;

        public StateCovariancePair(SimpleMatrix x, SimpleMatrix P) {
            this.x = x;
            this.P = P;
        }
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
    private NavigableMap<Long, StateCovariancePair> stateCovPairMap;

    // stored pose to compute u vector
    private Pose2d lastUpdatePose;

    private long lastPredictTime;
    private long lastUpdateTime;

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


        stateCovPairMap.put(currTime, new StateCovariancePair(x, P));

        // UPDATE

        AprilTagDetection tag = detectionCollector.get();
        long updateTime = tag.frameAcquisitionNanoTime;

        // fix later
        if(!(tag.id == 20 || tag.id == 24)) {
            // also bye bye!
            return vel;
        }

        if(updateTime < stateCovPairMap.firstKey()) {
            // bye bye! we dont have data so we cant do this
            return vel;
        }

        // I apologize if ive hurt anyone, I didn't mean to I just don't want to figure out outer products
        SimpleMatrix[] ySigmas = new SimpleMatrix[7];
        SimpleMatrix[] zSigmas = new SimpleMatrix[7];

        double[] stateWeights = new double[7];
        double[] covWeights = new double[7];

        double n = x.getNumElements();
        double lambda = PARAMS.alpha * PARAMS.alpha * (n - PARAMS.kappa) - n;

        stateWeights[0] = lambda / (n + lambda);
        covWeights[0] = lambda / (n + lambda) + 1 + PARAMS.alpha * PARAMS.alpha + PARAMS.beta;



        return vel;
    }


    private StateCovariancePair interpolate (long timestamp) {

        Map.Entry<Long, StateCovariancePair> beforeEntry = stateCovPairMap.floorEntry(timestamp);
        Map.Entry<Long, StateCovariancePair> afterEntry = stateCovPairMap.ceilingEntry(timestamp);

        // I think simply interpolating is fine tbh

        StateCovariancePair before = beforeEntry.getValue();
        StateCovariancePair after = afterEntry.getValue();


        long beforeTime = Objects.requireNonNull(beforeEntry).getKey();
        long afterTime = Objects.requireNonNull(afterEntry).getKey();


        double dt = (double) (timestamp - beforeTime) / 1e9;

        // 0 - 1 its the lerp coeff
        double k = (double) (timestamp - beforeTime) / (double) (afterTime - beforeTime);


        SimpleMatrix resultX = new SimpleMatrix(new double[] {
                before.x.get(0) + (after.x.get(0) - before.x.get(0)) * k,
                before.x.get(1) + (after.x.get(1) - before.x.get(1)) * k,
                before.x.get(2) + Rotation2d.fromDouble(after.x.get(2)).minus(Rotation2d.fromDouble(before.x.get(2))) * k
        });



        // this one is an approximation that holds well enough imo, idrk
        SimpleMatrix resultP = beforeEntry.getValue().P.plus(Q.scale(dt));

        return new StateCovariancePair(x, resultP); // placeholder
    }
}
