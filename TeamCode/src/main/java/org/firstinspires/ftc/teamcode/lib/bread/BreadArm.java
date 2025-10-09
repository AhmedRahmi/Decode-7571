package org.firstinspires.ftc.teamcode.lib.bread;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

//import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;
import org.firstinspires.ftc.teamcode.lib.util.AngleHelper;

public class BreadArm extends PositionableMotor{

    private PositionableMotor motor;
    private BreadHand hand;

    //private PIDController controller;

    //delta timer
    private ElapsedTime deltaTimer;

    //arm details
    private double rotations;
    private double rotatorError;
    private double rotatorLastError;
    private double rotatorTotalError;
    private double rotatorDervError;

    private double lastTime = 0;

//    private double p = BreadConstants.ROT_P_GAIN;
//    private double i = BreadConstants.ROT_I_GAIN;
//    private double d = BreadConstants.ROT_D_GAIN;
//    private double f = BreadConstants.ROT_F_GAIN;


    public BreadArm (DcMotorEx motor, double gearRatio, double tickRatio){

        super(motor, gearRatio, tickRatio);

        this.deltaTimer = new ElapsedTime();

        setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        //controller = new PIDController(p, i, d);
    }

    public boolean checkIfHome () {
        return getRotations() < 0.01 && getRotations() > -0.01;
    }
    public void raiseAngleAdjusterUp(boolean depositingSample){
        if (depositingSample == true){
            //rotateTo(rotationsFromAngle(90), BreadConstants.ANG_MAX_VEL_ROT);
            setRawPosition(4400);
        }
        else{
            //rotateTo(rotationsFromAngle(45), BreadConstants.ANG_MAX_VEL_ROT);
            setRawPosition(1250);
        }
    }

    public void raiseForInspection(){
        setRawPosition(1900);
    }

    public void bringHome(){
        rotateTo(0, BreadConstants.ANG_MAX_VEL_ROT);
    }

    public boolean isAngleAdjusterSet(boolean depositingSample){
        if (depositingSample){
            return (getRotations() == rotationsFromAngle(90));
        }
        else{
            return (getRotations() == rotationsFromAngle(45));
        }
    }

    /**
     * @return the inches of string from the desired angle of the arm to horizontal plane of robot
     */
    public double stringLengthFromAngle (double angle) {
        double hookX = BreadConstants.AA_HOOK_DIST * Math.sin(angle - BreadConstants.AA_HOOK_ANGLE);
        double hookY = BreadConstants.AA_HOOK_DIST * Math.cos(angle - BreadConstants.AA_HOOK_ANGLE);

        return Math.hypot(hookX + BreadConstants.AA_AXLE_OFFSET, BreadConstants.AA_TOP_HEIGHT - hookY);
    }

    public double rotationsFromAngle (double angle) {
        double length = stringLengthFromAngle(Math.PI * 0.5) - stringLengthFromAngle(Math.toRadians(90-angle));

        return inchesToRotations(length);
    }

    /**
     * @return the inches of string from the desired angle of the arm to horizontal plane of robot
     */
    public double inchesToRotations (double inches) {
        return inches / (2 * Math.PI * BreadConstants.ANG_SPOOL_RADIUS) / gearRatio;
    }

    /**
     * @brief set power of motor to zero to decrease stress
     */
    public void shutDown(){
        setPower(0);
    }

//    public void updatePIDArm () {
//
//        double dt = deltaTimer.milliseconds() - lastTime;
//
//        // proportional
//        rotatorError = getRotatorRadians();
//
//        // derivative
//        rotatorDervError = (rotatorError-rotatorLastError) / dt;
//
//        // integral
//        rotatorTotalError += rotatorError * dt;
//
//        // integral windup preventer
//        if(Math.abs(rotatorTotalError) > 1/BreadConstants.ROT_I_GAIN) {
//            rotatorTotalError = Math.signum(rotatorTotalError) * 1/BreadConstants.ROT_I_GAIN;
//        }
//
//
//        double correction =
//                BreadConstants.ROT_P_GAIN * rotatorError +
//                BreadConstants.ROT_I_GAIN * rotatorTotalError +
//                BreadConstants.ROT_D_GAIN * rotatorDervError;
//
//        leftRotator.rotateSpeedRadians(correction);
//        rightRotator.rotateSpeedRadians(correction);
//
//        rotatorLastError = rotatorError;
//    }

//    public void updateArmPID(){
//        leftRotator.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        rightRotator.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//
//
//        while (Math.abs(leftRotator.getAngleDegrees() - getDesiredRotatorDegrees()) > 1){
//            double current = this.getRotatorDegrees() * BreadConstants.ROT_TPR/360;
//            double pid = controller.calculate(current, this.rotatorAngleRadians * BreadConstants.ROT_TPR/(2* Math.PI));
//            double ff = Math.cos(this.rotatorAngleRadians - Math.toRadians(40.32)) * f;
//            double power = pid + ff;
//
//            setPowers(power);
//        }
//
//
//        setPowers(0);
//
//    }

}