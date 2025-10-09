package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.lib.bread.BreadTeleOp;


@TeleOp(group="Comp")

public class IHateInspection extends BreadTeleOp {

    boolean done = false;
    int returnStepNumber = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        setup();

        this.bread.arm.raiseForInspection();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while(!isStopRequested()){

            update();

            telemetry.update();
        }
    }
}
