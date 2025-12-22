package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class AutoActions {

    public static BreadBot breadBot;

    public static ElapsedTime deltaTimer = new ElapsedTime();

    public static void setBreadBot(BreadBot breadBot) {
        AutoActions.breadBot = breadBot;

    }

    public static class SpinUpShooterAction implements Action {
        double targetVel = 0;
        boolean firstTime = true;

        public SpinUpShooterAction () {
            this.targetVel = BreadConstants.SHOOTER_VELOCITY;
        }
        public SpinUpShooterAction (double targetVel) {
            this.targetVel = targetVel;
        }

        public boolean run (TelemetryPacket t) {

            t.addLine("Shooter Vel: " + breadBot.shooter.getRPS());

            if(firstTime) {
                AutoActions.breadBot.shooter.spinUp(targetVel);
                firstTime = false;

                return true;
            }

            if(!AutoActions.breadBot.shooter.isAtSpeed(targetVel)) {
                return true;
            }

            return false;
        }
    }


    public static class StopShooterAction implements Action {

        public StopShooterAction (){}

        public boolean run (TelemetryPacket t) {
            AutoActions.breadBot.shooter.stop();
            return false;
        }

    }

    public static class SpinUpIntakeAction implements Action {

        public SpinUpIntakeAction () {}

        public boolean run (TelemetryPacket t) {
            breadBot.intake.spinUp();
            breadBot.transfer.spinUp();


            return false;
        }
    }


    public static class ShootAction implements Action {

        boolean firstTime = true;
        double startTime;
        double currTime;
//        public Shoot () {}

        public boolean run (TelemetryPacket t) {
            if(firstTime) {
                firstTime = false;
                startTime = AutoActions.deltaTimer.milliseconds();

                return true;
            }

            currTime = AutoActions.deltaTimer.milliseconds();

            if(currTime - startTime > 500) {
                AutoActions.breadBot.transfer.closeGate();
                AutoActions.breadBot.transfer.stop();
                return false;
            }

            if(currTime - startTime > 200) {
                AutoActions.breadBot.transfer.spinUp();
                return true;
            }

            AutoActions.breadBot.transfer.openGate();
            return true;
        }

    }


    public static class DetectPattern implements Action {

        public DetectPattern () {}

        public boolean run(TelemetryPacket t){
            return false;
        }

    }

}
