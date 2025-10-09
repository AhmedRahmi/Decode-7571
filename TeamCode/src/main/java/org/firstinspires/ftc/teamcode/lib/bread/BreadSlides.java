package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.lib.motion.PositionableMotor;

public class BreadSlides extends PositionableMotor {

    public BreadSlides(DcMotorEx motor, double gearRatio, double tickRatio){
        super(motor, gearRatio, tickRatio);

        // brake at zero
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // hard reset encoders
        hardResetEncoders();

        super.tickOffset = 0;

        // enable
        enable();

        super.limitsEnabled = false;
    }

    public BreadSlides(DcMotorEx motor, double gearRatio, double tickRatio, double lowerLimit, double upperLimit){
        super(motor, gearRatio, tickRatio, lowerLimit, upperLimit);
    }

    public void raiseSlidesUp(int level, boolean sample){
        if (sample){
            if (level == 1){
                rotateTo(inchesToRotations(10),BreadConstants.SLI_MAX_VEL_ROT);
            }
            else{
                rotateTo(inchesToRotations(BreadConstants.SLI_MAX_EXT_TALL_IN),BreadConstants.SLI_MAX_VEL_ROT);
            }
        }
        else{
            if (level == 1){
                rotateTo(inchesToRotations(3),BreadConstants.SLI_MAX_VEL_ROT);
            }
            else{
                rotateTo(inchesToRotations(19),BreadConstants.SLI_MAX_VEL_ROT);
            }
        }
    }

    public void extendSlidesAcross(){
        rotateTo(inchesToRotations(BreadConstants.SLI_MAX_EXT_HOR_DEF_IN), BreadConstants.SLI_MAX_VEL_ROT);
    }

    public void bringHome(){
        rotateTo(0, BreadConstants.SLI_MAX_VEL_ROT);
    }

    public boolean areSlidesHome(){
        return (getRotations() < 0.05);
    }

    public boolean areSlidesExtended(){
        return (getRotations() > inchesToRotations(BreadConstants.SLI_MAX_EXT_TALL_IN) - 0.01);
    }


    public double inchesToRotations(double inches){
        return inches / (2 * Math.PI * BreadConstants.SLI_SPOOL_RADIUS);
    }

    public double rotationsToInches(double rotations){
        return rotations * 2 * Math.PI * BreadConstants.SLI_SPOOL_RADIUS;
    }





}