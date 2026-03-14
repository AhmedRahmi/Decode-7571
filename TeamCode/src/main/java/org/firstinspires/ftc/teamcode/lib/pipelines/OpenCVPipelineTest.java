package org.firstinspires.ftc.teamcode.lib.pipelines;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.Localizer;
import org.firstinspires.ftc.teamcode.UnscentedKalmanFilterLocalizer;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.bread.BreadVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;
import org.openftc.easyopencv.OpenCvWebcam;


import org.openftc.easyopencv.OpenCvWebcam;

import java.util.ArrayList;

@TeleOp
public class OpenCVPipelineTest extends BreadTeleOp {

    @Override
    public void runOpMode() throws InterruptedException {
        setup();

        MultipleTelemetry dashTelem = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Localizer kalmanFilter = new UnscentedKalmanFilterLocalizer(bread.drive.drive.localizer);

        waitForStart();

        while(opModeIsActive()) {
            bread.drive.drive.updatePoseEstimate();
            Pose2d odoPose = bread.drive.drive.localizer.getPose();



            ArrayList<AprilTagDetection> detections = bread.vision.getDetections();

            AprilTagDetection detection;

            if(!detections.isEmpty()){
                detection = detections.get(0);

                Position pos = detection.robotPose.getPosition();
                YawPitchRollAngles ypr = detection.robotPose.getOrientation();

                long time = System.nanoTime();

                double millisSinceDetection = (time - detection.frameAcquisitionNanoTime) / 1e9 * 1000;

                AprilTagPoseRaw tagRawPose = detection.rawPose;
                AprilTagMetadata metadata = detection.metadata;
                Quaternion tagQ = metadata.fieldOrientation;

                double tagAngle = Math.acos(tagQ.w);

                double tagAxesX = tagQ.x/Math.sin(tagAngle);
                double tagAxesY = tagQ.y/Math.sin(tagAngle);
                double tagAxesZ = tagQ.z/Math.sin(tagAngle);


                double norm = Math.hypot(Math.hypot(tagAxesX,tagAxesY),tagAxesZ);

                Orientation tagOrientation = tagQ.toOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.RADIANS);




                double rawP = Math.asin(-tagRawPose.R.get(1,2));

                double rawH;
                double rawB = 0;

                if(Math.cos(rawP) != 0) {
                    rawH = Math.atan2(tagRawPose.R.get(0, 2), tagRawPose.R.get(2, 2));
                    rawB = Math.atan2(tagRawPose.R.get(1, 0), tagRawPose.R.get(1, 1));
                } else {
                    rawH = Math.atan2(tagRawPose.R.get(0, 0), tagRawPose.R.get(2, 0));
                }



                Rotation2d tagRotation = Rotation2d.fromDouble(tagOrientation.thirdAngle - Math.PI/2);
                Rotation2d detectionRotation = Rotation2d.fromDouble(-rawH);


                double camYaw = tagRotation.minus(detectionRotation);


                double locationRotAngle = camYaw + Math.PI;
                double dx = Math.cos(locationRotAngle) * tagRawPose.z - Math.sin(locationRotAngle) * -tagRawPose.x;
                double dy = Math.sin(locationRotAngle) * tagRawPose.z + Math.cos(locationRotAngle) * -tagRawPose.x;


                double camX = -metadata.fieldPosition.get(0) + dx;
                double camY = -metadata.fieldPosition.get(1) + dy;


                double CAM_YAW_OFFSET = Math.PI;
                double CAM_X_OFFSET = 9; // TODO: correct the math!
                double CAM_Y_OFFSET = 0;


                double botTheta = camYaw - CAM_YAW_OFFSET;


                double rotatedXOff = Math.cos(botTheta) * CAM_X_OFFSET - Math.sin(botTheta) * CAM_Y_OFFSET;
                double rotatedYOff = Math.sin(botTheta) * CAM_X_OFFSET + Math.cos(botTheta) * CAM_Y_OFFSET;

                Pose2d botPose = new Pose2d(
                        camX + rotatedXOff,
                        camY + rotatedYOff,
                        botTheta

                );


                TelemetryPacket packet = new TelemetryPacket();
                packet.fieldOverlay().setStroke("#3F51B5");
                packet.fieldOverlay().setFill("#3F51B5");
                Drawing.drawRobot(packet.fieldOverlay(), botPose);

                packet.fieldOverlay().setStroke("#3FB551");
                packet.fieldOverlay().setFill("#3FB551");
                Drawing.drawRobot(packet.fieldOverlay(), odoPose);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);



                dashTelem.addData("tag angle a",  tagOrientation.firstAngle);
                dashTelem.addData("tag angle b",  tagOrientation.secondAngle);
                dashTelem.addData("tag angle c",  tagOrientation.thirdAngle);
                dashTelem.addData("tag norm",  norm);
                dashTelem.addData("tag axes x", tagRawPose.x);
                dashTelem.addData("tag axes y", tagRawPose.y);
                dashTelem.addData("tag axes z", tagRawPose.z);
                dashTelem.addData("tag time", millisSinceDetection);


//                dashTelem.addData("HEADING", camYaw / Math.PI * 180);
//                dashTelem.addData("X", camX);
//                dashTelem.addData("Y", actualY);


                dashTelem.addData("raw pitch", rawP);
                dashTelem.addData("raw bearing", rawB);
                dashTelem.addData("raw heading", rawH * 180 / Math.PI);
            }

            dashTelem.update();
        }
    }
}