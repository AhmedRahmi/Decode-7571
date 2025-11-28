package org.firstinspires.ftc.teamcode.lib.motion;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;



// I might make a doc that documents this uwa~
public class PIDFMotor extends PositionableMotor {

    double kV;
    double rpm;

    double rawTargetVel;
    double targetVel;
    double estimatedVel;

    double kPVel = 1;

    double controlOutput;

    public PIDFMotor (DcMotorEx motor, double gearRatio, double tickRatio, double rpm) {
        super(motor, gearRatio, tickRatio);

        this.rpm = rpm;

        // ts is the unit conversion factor for ticks/sec to power
        // default kPVel value is same as default kV value because of this
        // in tuning it should be a multiple of that ofc since one to one probably isnt the best

        this.kV = 1 / (tickRatio * rpm / 60);
        this.kPVel = 1 / (tickRatio * rpm / 60);
    }


    public void update() {
        targetVel = updateTargetVel();
        estimatedVel = getVelocityEstimate();

        double feedforward = targetVel * kV;
        double feedback = kPVel * (targetVel - estimatedVel);



        controlOutput = feedback + feedforward;


        this.setPower (controlOutput);
    }

    public double updateTargetVel () {
        return rawTargetVel;
    }

    public double getVelocityEstimate () {
        return getRawVelocity();
    }

}
