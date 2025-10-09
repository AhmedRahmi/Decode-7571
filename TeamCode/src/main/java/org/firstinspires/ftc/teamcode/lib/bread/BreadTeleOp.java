package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.util.AngleHelper;
import org.firstinspires.ftc.teamcode.lib.util.MathUtils;

public abstract class BreadTeleOp extends BreadOpMode {

    public double gyroOffset = 0.0;

    public enum ControlMode {
        GRABBING,
        DEPOSITING
    }

    public enum DepoMode {
        SAMPLE,
        SPECIMEN
    }

    private ControlMode currentControlMode = ControlMode.GRABBING;
    private DepoMode currentDepoMode = DepoMode.SAMPLE;
    private int sampleLevel = 0;
    boolean climbed = false;
    boolean extended = false;
    boolean perpendicularPickUp = false;
    boolean leftPickUp = false;
    boolean wall = false;

    private int returnStepNumber = 0;
    private int depositStepNumber = 0;

    public void setup() {

        initialize(hardwareMap);

    }

    public void update() {
        double delta = getDelta();

        resetDelta();

        updateControllerStates();

        //drive states
        if (gamepad1.y) {
            gyroOffset = super.bread.imu.getAngleRadians();
        }


        //drive -- fast, slow, reg
        if (gamepad1.a) {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1);
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1);
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1);

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);

        } else if (gamepad1.right_trigger > 0.05) {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.3;
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.45;
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1) *0.3;

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);

        } else {
            double forward = Range.clip(-gamepad1.left_stick_y, -1, 1) * 0.8;
            double strafe = Range.clip(gamepad1.left_stick_x, -1, 1) * 0.9;
            double rotate = Range.clip(gamepad1.right_stick_x, -1, 1) * 0.5;

            double temp = strafe * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset);
            forward = -strafe * Math.sin(super.bread.imu.getAngleRadians() - gyroOffset) + forward * Math.cos(super.bread.imu.getAngleRadians() - gyroOffset);
            strafe = temp;

            this.bread.drive.noRoadRunnerDriveFieldOriented(forward,strafe,rotate);
        }

        //overall controller states
        boolean changeSampleLevel = gamepadEx2.dpad_left_pressed || gamepadEx2.dpad_right_pressed;

        if (changeSampleLevel){
            this.sampleLevel++;
            this.sampleLevel = this.sampleLevel % 2;
        }

        // arm details

        switch (this.currentControlMode){

            case GRABBING:

                // controller states
                boolean switchToDepo = gamepadEx2.a_pressed;
                boolean switchDepoPos = gamepadEx2.b_pressed;
                boolean climb = gamepadEx2.x_pressed;
                boolean cancelClimb = gamepadEx2.dpad_down_pressed;
                boolean extend = gamepadEx2.y_pressed;
                boolean setWall = gamepadEx2.dpad_up_pressed;
                boolean hawk = gamepad2.left_trigger > 0.05; // wrist flicks down
                boolean tuah = gamepad2.right_trigger > 0.05; // claw mouth opens
                boolean spinningLeft = gamepadEx2.left_bumper_pressed;
                boolean goPerp = gamepadEx2.right_bumper_pressed;

                // automatic motion
                if (returnStepNumber == 0){
                    this.bread.slidesSystem.bringHome();
                    if (this.bread.slidesSystem.areSlidesHome()){
                        returnStepNumber++;
                    }
                }
                else if (!climbed){
                    this.bread.arm.bringHome();
                }

                if (goPerp && perpendicularPickUp){
                    perpendicularPickUp = false;
                }
                else if (goPerp){
                    perpendicularPickUp = true;
                }

                if (spinningLeft && leftPickUp){
                    leftPickUp = false;
                }
                else if (spinningLeft){
                    leftPickUp = true;
                }

                // controller inputs
                if (hawk && wall){
                    this.bread.hand.pickWallSpeci();
                }
                else if (hawk){
                    this.bread.hand.setPickUpFloor();
                    this.bread.hand.setDefaultPickupDirection(perpendicularPickUp, leftPickUp);
                    this.bread.hand.updatePickUpDirection(gamepad2.right_stick_x * 0.05); // controller override
                }
                else{
                    this.bread.hand.setNeutral();
                }

                if (tuah){
                    this.bread.hand.unclamp();
                }
                else{
                    this.bread.hand.clamp();
                }

                if (extend && !extended){
                    this.bread.slidesSystem.extendSlidesAcross();
                    extended = true;
                }
                else if (extend && extended){
                    this.bread.slidesSystem.bringHome();
                    extended = false;
                }

                if (climb){ // STAGE ONE ONLY
                    climbed = true;
                    this.bread.arm.raiseAngleAdjusterUp(false);
                }

                if (cancelClimb){
                    climbed = false;
                }

                if (setWall && wall){ // wall pickup
                    wall = false;
                }
                else if (setWall){
                    wall = true;
                }

                // switch conditions
                if (switchToDepo){
                    this.currentControlMode = ControlMode.DEPOSITING;
                }

                if (switchDepoPos){
                    if (this.currentDepoMode == DepoMode.SAMPLE){
                        this.currentDepoMode = DepoMode.SPECIMEN;
                    }
                    else{
                        this.currentDepoMode = DepoMode.SAMPLE;
                    }
                }

                break;

            case DEPOSITING:

                // controller states
                boolean switchToGrab = gamepadEx2.a_pressed;
                boolean tuah2 = gamepad2.right_trigger > 0.05;
                boolean hawk2 = gamepad2.left_trigger > 0.05;
                boolean extend2 = gamepadEx2.y_pressed;

                // resetting return steps
                returnStepNumber = 0;

                // controller inputs

                if (tuah2){
                    this.bread.hand.unclamp();
                }
                else{
                    this.bread.hand.clamp();
                }

                switch (this.currentDepoMode){

                    case SAMPLE:

                        this.bread.arm.raiseAngleAdjusterUp(true);

                        if (hawk2){
                            this.bread.hand.setDepoSample();
                        }
                        else{
                            this.bread.hand.setNeutral();
                        }

                        if(extend2){
                            this.bread.slidesSystem.raiseSlidesUp(this.sampleLevel, true);
                        }

                        break;

                    case SPECIMEN:

                        this.bread.hand.setDepoSpeci();

                        this.bread.arm.raiseAngleAdjusterUp(false);

                        if (extend2){
                            this.bread.slidesSystem.raiseSlidesUp(2, false);
                        }

                        break;

                }

                // switch conditions
                if (switchToGrab){
                    this.currentControlMode = ControlMode.GRABBING;
                }

                break;

        }

        //update....//

        //telemetry...//
        telemetry.addData("Control Mode: ", this.currentControlMode);
        telemetry.addData("Depositing Mode: ", this.currentDepoMode);
        telemetry.addData("Sample Level: ", this.sampleLevel);
        telemetry.addData("Left Perpendicular: ", this.leftPickUp);
        telemetry.addData("Right Perpendicular: ", this.perpendicularPickUp);
        telemetry.addData("Return Step Number: ", this.returnStepNumber);
        telemetry.addData("Deposit Step Number: ", this.depositStepNumber);
        telemetry.addData("Extend: ", this.extended);
        telemetry.addData("Wall Pickup: ", this.wall);
        telemetry.addData("Climb: ", this.climbed);
        telemetry.addData("Gyro offset: ", this.gyroOffset);
        telemetry.addData("Slides Tick Position: ", this.bread.slidesSystem.getRawPosition());
        telemetry.addData("Arm Tick Position: ", this.bread.arm.getRawPosition());

        telemetry.update();

        }

}
