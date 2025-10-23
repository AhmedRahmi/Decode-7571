package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class BreadConfig {
    public static class Hardware {
        // drive related hardware not included //

        // slides system motors

        // REAL STUFF
        public DcMotorEx conveyor;
        public DcMotorEx shooter;



        // OLD!
        public DcMotorEx angleAdjuster;
        public DcMotorEx slides;

        // degree of freedom servos (3)
        public Servo wristServo;
        public Servo twistServo;
        public Servo clawServo;

        public boolean complete(){   //make sure all hardware is configured (!null)
            return (this.angleAdjuster != null && this.slides != null && this.wristServo != null && this.twistServo != null && this.clawServo != null);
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

        hardware.angleAdjuster = hardwareMap.get(DcMotorEx.class, "angleAdjuster");
        hardware.angleAdjuster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        hardware.slides = hardwareMap.get(DcMotorEx.class, "slides");

        hardware.slides.setDirection(DcMotorSimple.Direction.REVERSE);
        hardware.slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        hardware.wristServo = hardwareMap.get(Servo.class, "wrist");
        hardware.twistServo = hardwareMap.get(Servo.class, "spin");
        hardware.clawServo = hardwareMap.get(Servo.class, "claw");

        hardware.clawServo.setDirection(Servo.Direction.REVERSE);
        hardware.wristServo.setDirection(Servo.Direction.REVERSE);

        return hardware;
    }
}