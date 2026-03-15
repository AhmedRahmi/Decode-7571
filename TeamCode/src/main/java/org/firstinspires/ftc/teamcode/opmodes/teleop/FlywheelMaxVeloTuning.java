package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;

@TeleOp @Config @Disabled
public class FlywheelMaxVeloTuning extends BreadTeleOp {

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        PIDFMotor motor = bread.shooter.getFlywheel();


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();



        while(!isStopRequested()){



            motor.setPower(1);


//            dashTelem.addData("target", Range.clip(targetRPM, -maxVel, maxVel));
            dashTelem.addData("velo", bread.shooter.getRPS());
//            dashTelem.addData("estimated", motor.getEstimatedVel() / BreadConstants.SHOOTER_TPR);
            dashTelem.update();
        }
    }
}