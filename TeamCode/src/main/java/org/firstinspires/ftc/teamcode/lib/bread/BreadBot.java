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
    public BreadShooter shooter;
    public BreadVision vision;


    public BreadBot(HardwareMap hardwareMap){

        // load hardware
        BreadConfig.Hardware hardware = BreadConfig.loadHardware(hardwareMap);

        // load drive
        drive = new BreadDrive(hardwareMap);

        // load imu
        imu = new Imu(hardwareMap.get(BNO055IMU.class, "imu"));




//        shooter = new BreadShooter();
        intake = new BreadIntake(hardware.intake, BreadConstants.INTAKE_GEAR_RATIO, BreadConstants.INTAKE_TPR);
        transfer = new BreadTransfer(hardware.conveyor, BreadConstants.CONVEYOR_GEAR_RATIO, BreadConstants.CONVEYOR_TPR, hardware.trigger);


    }


}
