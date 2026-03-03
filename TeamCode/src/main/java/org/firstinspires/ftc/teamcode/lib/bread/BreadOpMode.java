package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.lib.util.GamepadEx;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;

public abstract class BreadOpMode extends LinearOpMode {


    // global timer
    private ElapsedTime globalTimer;

    // delta
    private double delta;
    private double lastTime; // time between updateDelta calls

    // gamepads
    public GamepadEx gamepadEx1;
    public GamepadEx gamepadEx2;

    // bot config
    public BreadBot bread;


    /**
     * @return the amount of time passed since the last resetDelta call
     */
    /**
     * @return the time in seconds since initialize() has last been called
     */
    public double getGlobalTimeSeconds(){
        return globalTimer.seconds();
    }

    /**
     * @return the amount of time passed since the last resetDelta call
     */
    public double getDelta(){
        double time = this.getGlobalTimeSeconds();

        return time-lastTime;
    }

    /**
     * @brief Reset the delta timer to 0 seconds
     */
    public void resetDelta(){
        double time = this.getGlobalTimeSeconds();

        lastTime = time;
    }

    public void initialize(HardwareMap hardwareMap){ //initialize everything
        // construct abe
        this.bread = new BreadBot(hardwareMap);

        // construct global timer
        this.globalTimer = new ElapsedTime();

        this.gamepadEx1 = new GamepadEx(gamepad1);
        this.gamepadEx2 = new GamepadEx(gamepad2);
    }

    public void initialize(HardwareMap hardwareMap, MecanumDrive drive){ //initialize everything
        // construct abe
        this.bread = new BreadBot(hardwareMap, drive);

        // construct global timer
        this.globalTimer = new ElapsedTime();

        this.gamepadEx1 = new GamepadEx(gamepad1);
        this.gamepadEx2 = new GamepadEx(gamepad2);
    }


    public void updateControllerStates(){
        gamepadEx1.updateControllerStates();
        gamepadEx2.updateControllerStates();
    }
}
