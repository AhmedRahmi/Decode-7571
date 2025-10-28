package org.firstinspires.ftc.teamcode.lib.bread;

import android.icu.text.Transliterator;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.motion.PositionableServo;
import org.firstinspires.ftc.teamcode.lib.pipelines.TSEDetectionProcessor;
import org.firstinspires.ftc.teamcode.lib.util.Imu;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class BreadBot {

    public final BreadDrive drive;
    public Imu imu;



    public BreadIntake intake;
    public BreadTransfer transfer;

//    public BreadHand hand;
//    public BreadSlides slidesSystem;
//    public BreadArm arm;



    public BreadBot(HardwareMap hardwareMap){

        // load hardware
        BreadConfig.Hardware hardware = BreadConfig.loadHardware(hardwareMap);

        // load drive
        drive = new BreadDrive(hardwareMap);

        // load imu
        imu = new Imu(hardwareMap.get(BNO055IMU.class, "imu"));





        intake = new BreadIntake(hardware.intake, BreadConstants.INTAKE_GEAR_RATIO, BreadConstants.INTAKE_TPR);
        transfer = new BreadTransfer(hardware.conveyor, BreadConstants.CONVEYOR_GEAR_RATIO, BreadConstants.CONVEYOR_TPR, hardware.trigger);

//        slidesSystem = new BreadSlides(hardware.slides, BreadConstants.SLI_GEAR_RATIO, BreadConstants.SLI_TPR);
//
//        // load arm system (extension of PositionableMotor)
//        arm = new BreadArm(hardware.angleAdjuster, BreadConstants.ANG_GEAR_RATIO, BreadConstants.ANG_TPR);
//
//        // load hand
//        hand = new BreadHand(hardware.wristServo, hardware.twistServo, hardware.clawServo);


    }


}
