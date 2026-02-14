package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.bread.BreadConstants;
import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;
import org.firstinspires.ftc.teamcode.lib.motion.PIDFMotor;

@TeleOp
@Config
//@Disabled
public class FlywheelKStaticTuning extends BreadTeleOp {


    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        PIDFMotor motor = bread.shooter.getFlywheel();

//        kV = motor.getKV();
//        kP = motor.getKPVel();


        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        boolean flywheelStill = true;
        double kStatic = 0;

        while(!isStopRequested() && flywheelStill){
            kStatic += 0.0005;

            motor.setFeedforward(kStatic, 0, 0);
            motor.setTargetVelRotations(1);

            bread.shooter.update();

            if(motor.getRawVelocity() > 5) flywheelStill = false;


            dashTelem.addData("kStatic", kStatic);

            dashTelem.update();
        }

        while(!isStopRequested()) {
            bread.shooter.update();
        }
    }
}