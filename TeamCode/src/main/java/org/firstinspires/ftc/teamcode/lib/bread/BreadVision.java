package org.firstinspires.ftc.teamcode.lib.bread;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.lib.pipelines.ArtifactProcessor;
import org.firstinspires.ftc.teamcode.lib.pipelines.CameraStreamProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.concurrent.TimeUnit;

public class BreadVision {

    CameraName camera;
    Servo aim;

    AprilTagProcessor aprilTagProcessor;
    AprilTagLibrary tagLibrary;
    ArtifactProcessor artifactProcessor;
    CameraStreamProcessor dashboardProcessor;

    VisionPortal visionPortal;

    public ExposureControl exposureController;
    public GainControl gainController;

    public static Modes mode = Modes.NONE;

    public enum Modes {
        APRIL_TAG,
        ARTIFACT,
        NONE,
        NOT_STREAMING
    }


    public BreadVision(CameraName camera, AprilTagProcessor aprilTagProcessor, ArtifactProcessor artifactProcessor, CameraStreamProcessor dashboardProcessor) {
        this.camera = camera;
//        this.aim = aim;

        this.aprilTagProcessor = aprilTagProcessor;
        this.artifactProcessor = artifactProcessor;
        this.dashboardProcessor = dashboardProcessor;


        tagLibrary = AprilTagGameDatabase.getDecodeTagLibrary();

        this.visionPortal = new VisionPortal.Builder()
                .setCamera(camera)
                .addProcessors(aprilTagProcessor, artifactProcessor, dashboardProcessor)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .setAutoStopLiveView(true)
                .build();

        FtcDashboard.getInstance().startCameraStream(dashboardProcessor,60);


        // so uwu so owo so >.< as a method to stall the program
        while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {}

        createControllers();

    }


    public AprilTagMetadata getTagById (int id) {
        return tagLibrary.lookupTag(id);
    }


    // ignore these these are bum methods from a different swiveling camera design
    public void lookUp () {
        aim.setPosition(BreadConstants.CAMERA_UP);

        visionPortal.setProcessorEnabled(aprilTagProcessor, true);
        visionPortal.setProcessorEnabled(artifactProcessor, false);
    }

    public void lookDown () {
        aim.setPosition(BreadConstants.CAMERA_DOWN);

        visionPortal.setProcessorEnabled(aprilTagProcessor, false);
        visionPortal.setProcessorEnabled(artifactProcessor, true);
    }


    public void createControllers () {
        this.exposureController = visionPortal.getCameraControl(ExposureControl.class);
        this.gainController = visionPortal.getCameraControl(GainControl.class);
    }

    public void setExposure (int exposure, TimeUnit unit) {
        exposureController.setExposure(exposure, unit);
    }
    public long getExposure (TimeUnit unit) {
        return exposureController.getExposure(unit);
    }
    public void setExposureMode (ExposureControl.Mode mode) {
        exposureController.setMode(mode);
    }

    public ExposureControl.Mode getExposureMode() {
        return exposureController.getMode();
    }
    public void setGain(int gain) {
        gainController.setGain(gain);
    }
    public int getGain() {
        return gainController.getGain();
    }

    public void stopProcessors () {
        visionPortal.setProcessorEnabled(artifactProcessor, false);
        visionPortal.setProcessorEnabled(aprilTagProcessor, false);

        mode = Modes.NONE;
    }

    public void stopStreaming() {
        stopProcessors();
        visionPortal.stopStreaming();

        mode = Modes.NOT_STREAMING;
    }

    public void startStreaming(Modes startMode) {
        if(mode != Modes.NOT_STREAMING ) {
            throw new RuntimeException("called startStreaming while BreadVision instance was already streaming \n\n pure idiocy, check up on ur codebase");
        }

        if(startMode == Modes.NOT_STREAMING) {
            throw new RuntimeException("Started streaming with invalid mode NOT_STREAMING");
        }

        if(startMode == Modes.APRIL_TAG) {lookUp();}
        else if(startMode == Modes.ARTIFACT) {lookDown();}
        else stopProcessors();

        visionPortal.resumeStreaming();
    }

    public void startStreaming() {
        if(mode != Modes.NOT_STREAMING) {
            throw new RuntimeException("called startStreaming while BreadVision instance was already streaming \n\n pure idiocy, check up on ur codebase");
        }

        stopProcessors();
        visionPortal.resumeStreaming();
    }

    public ArrayList<AprilTagDetection> getDetections () {
        return aprilTagProcessor.getDetections();
    }


}
