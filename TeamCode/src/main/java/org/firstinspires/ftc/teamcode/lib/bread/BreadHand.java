package org.firstinspires.ftc.teamcode.lib.bread;

import com.qualcomm.robotcore.hardware.Servo;

public class BreadHand {

    private Servo clawServo;
    private Servo wristServo;
    private Servo spinServo;

    private double spinPos;

    public BreadHand (Servo wrist, Servo spin, Servo claw){

        this.wristServo = wrist;
        this.spinServo = spin;
        this.clawServo = claw;

    }


    public void setSpinPos (double spinPos) {

        this.spinPos = Math.max(0, Math.min(spinPos, 1));
        this.spinServo.setPosition(spinPos);

    }

    public double getSpinPos () { return spinPos; }

    public void setNeutral(){

        this.wristServo.setPosition(BreadConstants.WRIST_STRAIGHT);
        setSpinPos(BreadConstants.SPIN_STRAIGHT);

    }
    public void setPickUpFloor () {
        this.wristServo.setPosition(BreadConstants.WRIST_PICK);
    }


    public void setDefaultPickupDirection(boolean perpendicular, boolean spinningLeft){

        if (perpendicular){
            setSpinPos(BreadConstants.SPIN_PERPENDICULAR);
        }
        else if (spinningLeft){
            setSpinPos(BreadConstants.SPIN_OTHER_PERPENDICULAR);
        }
        else{
            setSpinPos(BreadConstants.SPIN_STRAIGHT);
        }

    }
    
    public void updatePickUpDirection (double vel) {
        setSpinPos(spinPos - vel);
    }

    public void setDepoSample(){

        this.wristServo.setPosition(BreadConstants.WRIST_BACK);
        setSpinPos(BreadConstants.SPIN_STRAIGHT);

    }

    public void pickWallSpeci() {

        this.wristServo.setPosition(BreadConstants.WRIST_WALL);
        setSpinPos(BreadConstants.SPIN_STRAIGHT);

    }

    public void setDepoSpeci(){

        this.wristServo.setPosition(BreadConstants.WRIST_SPECI);
        setSpinPos(BreadConstants.SPIN_STRAIGHT);

    }

    public void clamp(){
        this.clawServo.setPosition(BreadConstants.CLAW_CLOSED);
    }

    public void unclamp(){
        this.clawServo.setPosition(BreadConstants.CLAW_OPEN);
    }



}
