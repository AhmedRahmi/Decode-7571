package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;

public class BreadConfig {
    public static class Hardware {
        // drive related hardware not included //

        // slides system motors

        // REAL STUFF
        public DcMotorEx conveyor;
        public DcMotorEx shooter;

        public DcMotorEx auxillaryShooter;

        public VoltageSensor voltageSensor;

        public DcMotorEx intake;


        public Servo leftGate;
        public Servo rightGate;


        public CameraName camera;
        public Servo aim;

        public NormalizedColorSensor colorSensor;
        public DistanceSensor rangeSensor;




        public boolean complete(){   //make sure all hardware is configured (!null)
            return (this.conveyor != null && this.intake != null && this.rightGate != null && this.leftGate != null && this.shooter != null && colorSensor != null);
        }
    }

    /**
     * @brief Loads hardware from hardwareMap into an BreadConfig.Hardware class
     *
     * This is where to change the names of imports in hardware. these should be used in every class and opmode involving Bread
     *
     * @param hardwareMap
     * @return
     */
    public static BreadConfig.Hardware loadHardware(HardwareMap hardwareMap){
        BreadConfig.Hardware hardware = new BreadConfig.Hardware();

        hardware.conveyor = hardwareMap.get(DcMotorEx.class, "conveyor");
        hardware.conveyor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        hardware.conveyor.setDirection(DcMotorSimple.Direction.REVERSE);


        hardware.intake = hardwareMap.get(DcMotorEx.class, "intake");
        hardware.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        hardware.intake.setDirection(DcMotorSimple.Direction.REVERSE);
//        hardware.shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        hardware.shooter = hardwareMap.get(DcMotorEx.class, "outtake");
//        hardware.shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        hardware.shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        hardware.shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        hardware.auxillaryShooter = hardwareMap.get(DcMotorEx.class, "auxOuttake");
//        hardware.shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        hardware.auxillaryShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        hardware.auxillaryShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        hardware.leftGate = hardwareMap.get(Servo.class, "lgate");
        hardware.rightGate = hardwareMap.get(Servo.class, "rgate");
        hardware.rightGate.setDirection(Servo.Direction.REVERSE);


//        hardware.colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        hardware.rangeSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
        hardware.voltageSensor = hardwareMap.voltageSensor.iterator().next();


//        hardware.camera = hardwareMap.get(CameraName.class, "webcam");

//        hardware.aim = hardwareMap.get(Servo.class, "cam");



        return hardware;
    }
}