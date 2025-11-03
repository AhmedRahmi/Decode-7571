package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.lib.pipelines.AprilTagDetectionPipeline;
import org.openftc.easyopencv.OpenCvCamera;

public class BreadVision {

    OpenCvCamera camera;
    Servo aim;
    public BreadVision(OpenCvCamera camera, Servo aim, AprilTagDetectionPipeline, ) {
        this.camera = camera;
        this.aim = aim;
    }

    public void lookUp () {
        aim.setPosition(BreadConstants.CAMERA_UP);
    }

    public void lookDown () {
        aim.setPosition(BreadConstants.CAMERA_DOWN);
    }

}
