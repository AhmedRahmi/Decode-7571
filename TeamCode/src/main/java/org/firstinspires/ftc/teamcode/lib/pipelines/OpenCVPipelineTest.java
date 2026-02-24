package org.firstinspires.ftc.teamcode.lib.pipelines;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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

        waitForStart();

        while(opModeIsActive()) {
            ArrayList<AprilTagDetection> detections = bread.vision.getDetections();

            AprilTagDetection detection;

            if(!detections.isEmpty()){
                detection = detections.get(0);

                Position pos = detection.robotPose.getPosition();
                YawPitchRollAngles ypr = detection.robotPose.getOrientation();


                AprilTagPoseRaw tagRawPose = detection.rawPose;

                AprilTagMetadata metadata = detection.metadata;

                dashTelem.addData("ftc x", tagRawPose.x);
                dashTelem.addData("ftc y", tagRawPose.y);
                dashTelem.addData("ftc z", tagRawPose.z);


                dashTelem.addData("tag x", metadata.fieldPosition.get(0));
                dashTelem.addData("tag y", metadata.fieldPosition.get(1));
                dashTelem.addData("tag z", metadata.fieldPosition.get(2));


                Quaternion tagQ = metadata.fieldOrientation;

                double tagAngle = Math.acos(tagQ.w);

                double tagAxesX = tagQ.x/Math.sin(tagAngle);
                double tagAxesY = tagQ.y/Math.sin(tagAngle);
                double tagAxesZ = tagQ.z/Math.sin(tagAngle);


                double norm = Math.hypot(Math.hypot(tagAxesX,tagAxesY),tagAxesZ);

                Orientation tagOrientation = tagQ.toOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.DEGREES);



                dashTelem.addData("tag angle a",  tagOrientation.firstAngle);
                dashTelem.addData("tag angle b",  tagOrientation.secondAngle);
                dashTelem.addData("tag angle c",  tagOrientation.thirdAngle);
                dashTelem.addData("tag norm",  norm);
                dashTelem.addData("tag axes x", tagAxesX);
                dashTelem.addData("tag axes y", tagAxesY);
                dashTelem.addData("tag axes z", tagAxesZ);


                dashTelem.addData("ftc yaw", ypr.getYaw());
                dashTelem.addData("ftc pitch", ypr.getPitch());
                dashTelem.addData("ftc roll", ypr.getRoll());
            }

            dashTelem.update();
        }
    }
}