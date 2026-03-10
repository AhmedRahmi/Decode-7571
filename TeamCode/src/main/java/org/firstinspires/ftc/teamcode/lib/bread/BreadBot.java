package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.pipelines.ArtifactProcessor;
import org.firstinspires.ftc.teamcode.lib.pipelines.CameraStreamProcessor;
import org.firstinspires.ftc.teamcode.lib.util.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.lib.util.Imu;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class BreadBot {

    public final BreadDrive drive;
    public Imu imu;



    public BreadIntake intake;
    public BreadTransfer transfer;
    public BreadShooter shooter;
    public BreadVision vision;

    public CachingVoltageSensor voltageSensor;



    public BreadBot(HardwareMap hardwareMap){

        // load hardware
        BreadConfig.Hardware hardware = BreadConfig.loadHardware(hardwareMap);


        // create cachingVoltageSensor
        voltageSensor = new CachingVoltageSensor(hardware.voltageSensor);

        // load drive
        drive = new BreadDrive(hardwareMap, voltageSensor);

        // load imu
        imu = new Imu(hardwareMap.get(IMU.class, "imu"));





        AprilTagProcessor tagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getDecodeTagLibrary())
//                .setLensIntrinsics(822.317,  822.317, 319.495, 242.502)
                .build();




        ArtifactProcessor artifactProcessor = new ArtifactProcessor();

        CameraStreamProcessor dashboardProcessor = new CameraStreamProcessor();



        vision = new BreadVision(hardware.camera, tagProcessor, artifactProcessor, dashboardProcessor);

        shooter = new BreadShooter(hardware.shooter, hardware.auxillaryShooter, BreadConstants.SHOOTER_GEAR_RATIO,BreadConstants.SHOOTER_TPR, voltageSensor);
        intake = new BreadIntake(hardware.intake, BreadConstants.INTAKE_GEAR_RATIO, BreadConstants.INTAKE_TPR);
        transfer = new BreadTransfer(hardware.conveyor, BreadConstants.CONVEYOR_GEAR_RATIO, BreadConstants.CONVEYOR_TPR, hardware.leftGate, hardware.rightGate, hardware.rangeSensor);


    }


    public BreadBot(HardwareMap hardwareMap, MecanumDrive drive){

        // load hardware
        BreadConfig.Hardware hardware = BreadConfig.loadHardware(hardwareMap);


        // create cachingVoltageSensor
        voltageSensor = new CachingVoltageSensor(hardware.voltageSensor);

        // load drive
        this.drive = new BreadDrive(hardwareMap, voltageSensor, drive);

        // load imu
        imu = new Imu(hardwareMap.get(IMU.class, "imu"));





        AprilTagProcessor tagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getDecodeTagLibrary())
                .setLensIntrinsics(822.317,  822.317, 319.495, 242.502)
                .build();




        ArtifactProcessor artifactProcessor = new ArtifactProcessor();

        CameraStreamProcessor dashboardProcessor = new CameraStreamProcessor();



        vision = new BreadVision(hardware.camera, tagProcessor, artifactProcessor, dashboardProcessor);

        shooter = new BreadShooter(hardware.shooter, hardware.auxillaryShooter, BreadConstants.SHOOTER_GEAR_RATIO,BreadConstants.SHOOTER_TPR, voltageSensor);
        intake = new BreadIntake(hardware.intake, BreadConstants.INTAKE_GEAR_RATIO, BreadConstants.INTAKE_TPR);
        transfer = new BreadTransfer(hardware.conveyor, BreadConstants.CONVEYOR_GEAR_RATIO, BreadConstants.CONVEYOR_TPR, hardware.leftGate, hardware.rightGate, hardware.rangeSensor);


    }


}
