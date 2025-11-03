package org.firstinspires.ftc.teamcode.lib.bread;

import android.util.Size;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lib.pipelines.AprilTagDetectionPipeline;
import org.firstinspires.ftc.teamcode.lib.pipelines.ArtifactDetectionPipeline;
import org.firstinspires.ftc.vision.VisionPortal;
import org.openftc.easyopencv.OpenCvCamera;

public class BreadVision {

    OpenCvCamera camera;
    Servo aim;

    AprilTagDetectionPipeline aprilTagProcessor;
    ArtifactDetectionPipeline artifactProcessor;


    VisionPortal visionPortal;
    public BreadVision(OpenCvCamera camera, Servo aim, AprilTagDetectionPipeline aprilTagProcessor, ArtifactDetectionPipeline artifactProcessor) {
        this.camera = camera;
        this.aim = aim;

        this.aprilTagProcessor = aprilTagProcessor;
        this.artifactProcessor = artifactProcessor;

        this.visionPortal = new VisionPortal.Builder()
                .setCamera(this.camera)
                .addProcessor(aprilTagProcessor)
                .addProcessor(artifactProcessor)
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .setAutoStopLiveView(true)
                .build();

    }

    public void lookUp () {
        aim.setPosition(BreadConstants.CAMERA_UP);
    }

    public void lookDown () {
        aim.setPosition(BreadConstants.CAMERA_DOWN);
    }

}
