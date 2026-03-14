package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Twist2d;

import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.factory.DecompositionFactory_DDRM;
import org.ejml.interfaces.decomposition.CholeskyDecomposition_F64;
import org.ejml.simple.SimpleMatrix;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.lib.pipelines.AprilTagDetectionPipeline;
import org.firstinspires.ftc.teamcode.lib.util.MathUtils;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;

import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;

@Config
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

    // of course the rolling shutter cameras are ass for this, we will switch to arducam if our season doesnt end (March 15 GO ALUMINEERS AT MASS STATES)
    // then we can get measurements on the move, for now I will probably just reject bad measurements/on the move ones

    //========================================================================

    // extraneous params, for now just camera position stuff, Q,R and sigma point parameters
    public static class Params {
        public double CAM_OFFSET_HEADING = Math.PI;
        public double CAM_OFFSET_X = -9;
        public double CAM_OFFSET_Y = 0;


        public double [] Qinitial = {0.3,0.3,0.005}; // idk needs tuning
        public double [] Rinitial = {2,2,0.03};


        public double alpha = 0.5;
        public double kappa = 0; // (3-n) so thats zero
        public double beta = 2; // uhh shit 2 for now but like this problem is defo non gausian so mean needs more weight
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

    // cholsky solver
    CholeskyDecomposition_F64<DMatrixRMaj> cholsky;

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

        P = Q.copy();  // this isnt quite right I dont think but its alr for now

        cholsky = DecompositionFactory_DDRM.chol(P.getNumRows(),true);;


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
        // ok lie maybe I do those goofballs are probably inaccurate resetting auto
        // /resetting gyro at auto start, but I don't wanna use ts in auto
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

        AprilTagDetection detection = detectionCollector.get();
        long updateTime = detection.frameAcquisitionNanoTime;

        // fix later
        if(!(detection.id == 20 || detection.id == 24)) {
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

        double n = x.getNumElements();
        double lambda = PARAMS.alpha * PARAMS.alpha * (n - PARAMS.kappa) - n;

        double meanWeight0 = lambda / (n + lambda);
        double covWeight0 = lambda / (n + lambda) + 1 - PARAMS.alpha * PARAMS.alpha + PARAMS.beta;

        double sigmaWeight = 1 / (2 * (n + lambda));


        // create my sigmas, means first then the outers
        StateCovariancePair xPMeasureTime = interpolate(updateTime);

        ySigmas[0] = xPMeasureTime.x;
        zSigmas[0] = H(xPMeasureTime.x, detection);

        // get the cholsky decomposition
        cholsky.decompose(xPMeasureTime.P.getDDRM());
        SimpleMatrix L = SimpleMatrix.wrap(cholsky.getT(null));

        SimpleMatrix muZ = zSigmas[0].scale(meanWeight0);


        for(int i = 0; i < 3; i ++) {
            SimpleMatrix LCol = L.getColumn(i);

            ySigmas[i + 1] = ySigmas[0].plus(LCol);
            ySigmas[i + 4] = ySigmas[0].minus(LCol);

            zSigmas[i + 1] = H(ySigmas[i + 1], detection);
            zSigmas[i + 4] = H(ySigmas[i + 4], detection);

            muZ = muZ
                    .plus(zSigmas[i+1].scale(sigmaWeight))
                    .plus(zSigmas[i+4].scale(sigmaWeight));
        }

        SimpleMatrix meanDiffZ = zSigmas[0].minus(muZ);
        SimpleMatrix meanDiffY = ySigmas[0].minus(xPMeasureTime.x);

        SimpleMatrix Pzz = meanDiffZ.mult(meanDiffZ.transpose()).scale(covWeight0);
        SimpleMatrix Pyz = meanDiffY.mult(meanDiffZ.transpose()).scale(covWeight0);

        for(int i = 1; i < 7; i ++) {
            meanDiffZ = zSigmas[i].minus(muZ);
            meanDiffY = ySigmas[i].minus(xPMeasureTime.x);

            Pzz = meanDiffZ.mult(meanDiffZ.transpose()).scale(sigmaWeight);
            Pyz = meanDiffY.mult(meanDiffZ.transpose()).scale(sigmaWeight);
        }

        Pzz = Pzz.plus(R);

        // owie super expensive step ... ok maybe the stupid loops are more expensive
        SimpleMatrix K = Pyz.mult(Pzz.invert());

        SimpleMatrix z = prepareMeasurement(detection);

        SimpleMatrix y = residual(z, muZ);
        // x + Ky, Phat + KPzzKT
        SimpleMatrix xUpdate = xPMeasureTime.x.plus(K.mult(y));
        SimpleMatrix PUpdate = xPMeasureTime.P.plus(
                K.mult(Pzz.mult(K.transpose()))
        );


        Pose2d measureEstPose = matToPose2d(xPMeasureTime.x);
        Pose2d measureUpdPose = matToPose2d(xUpdate);

        for(Map.Entry<Long, StateCovariancePair> xPEntry:stateCovPairMap.tailMap(updateTime).entrySet()) {
            long entryTime = xPEntry.getKey();
            StateCovariancePair xPCurr = xPEntry.getValue();

            double dt = (double) (entryTime - updateTime) / 1e9;

            Pose2d currPose = matToPose2d(xPCurr.x);


            Twist2d odoTwist = currPose.minus(measureEstPose);

            SimpleMatrix xPropogate = pose2dToMat(measureUpdPose.plus(odoTwist));
            SimpleMatrix PPropogate = PUpdate.plus(Q.scale((dt)));

            stateCovPairMap.put(entryTime, new StateCovariancePair(xPropogate, PPropogate));
        }


        StateCovariancePair xP = stateCovPairMap.lastEntry().getValue();

        x = xP.x;
        P = xP.P;


        return vel;
    }


    private Pose2d matToPose2d (SimpleMatrix x) {
        return new Pose2d(
                x.get(0),
                x.get(1),
                x.get(2)
        );
    }

    private SimpleMatrix pose2dToMat (Pose2d pose) {
        return new SimpleMatrix(
                new double[] {
                       pose.position.x,
                       pose.position.y,
                       pose.heading.toDouble()
                }
        );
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


    private SimpleMatrix H (SimpleMatrix z, AprilTagDetection detection) {
        double botTheta = z.get(2);
        Orientation tagOrientation = detection.metadata.fieldOrientation.toOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.RADIANS);

        double rotatedXOff = Math.cos(botTheta) * PARAMS.CAM_OFFSET_X - Math.sin(botTheta) * PARAMS.CAM_OFFSET_Y;
        double rotatedYOff = Math.sin(botTheta) * PARAMS.CAM_OFFSET_X + Math.cos(botTheta) * PARAMS.CAM_OFFSET_Y;

        double camX = z.get(0) - rotatedXOff;
        double camY = z.get(1) - rotatedYOff;
        double camTheta = botTheta + PARAMS.CAM_OFFSET_HEADING;


        double dx = camX + detection.metadata.fieldPosition.get(0);
        double dy = camY + detection.metadata.fieldPosition.get(1);

        double locationRotAngle = camTheta + Math.PI;
        double rawZ  = Math.cos(-locationRotAngle) * dx - Math.sin(-locationRotAngle) * dy;
        double rawX = Math.sin(-locationRotAngle) * dx + Math.cos(-locationRotAngle) * dy;

        double detectionRotation = Rotation2d.fromDouble(tagOrientation.thirdAngle).minus(Rotation2d.fromDouble(camTheta));

        return new SimpleMatrix(new double[] {
                rawZ,
                -rawX,
                detectionRotation + Math.PI/2
        }); // placeholder
    }

    private SimpleMatrix prepareMeasurement(AprilTagDetection detection) {
        AprilTagPoseRaw tagRawPose = detection.rawPose;


        // me hate the sdk matrix, me love SimpleMatrix
        double rawP = Math.asin(-tagRawPose.R.get(1,2));
        double rawH;

        if(Math.cos(rawP) != 0) {
            rawH = Math.atan2(tagRawPose.R.get(0, 2), tagRawPose.R.get(2, 2));
        } else {
            rawH = Math.atan2(tagRawPose.R.get(0, 0), tagRawPose.R.get(2, 0));
        }


        return new SimpleMatrix(new double[] {
                tagRawPose.z,
                tagRawPose.x,
                rawH
        });
    }


    private SimpleMatrix residual(SimpleMatrix z, SimpleMatrix muZ) {
        return z.minus(muZ); // placeholder, not correct you need angle wrap
    }
}
