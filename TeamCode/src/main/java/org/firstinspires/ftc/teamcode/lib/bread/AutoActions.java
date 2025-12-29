package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.util.ElapsedTime;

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


            if(firstTime) {
                AutoActions.breadBot.shooter.spinUp(targetVel);
                firstTime = false;

                return true;
            }

            if(!AutoActions.breadBot.shooter.isAtSpeed()) {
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

    public static class UpdateSubsystemsAction implements Action {
        public UpdateSubsystemsAction() {}

        public boolean run(TelemetryPacket t) {
            breadBot.shooter.update();
            breadBot.transfer.updateColor();
            breadBot.transfer.updateBallScore();

            t.put("shooterVel", breadBot.shooter.getRPS());
            t.put("shooterAtSpeed", breadBot.shooter.isAtSpeed());

            return true;
        }
    }

    public static class StopIntakeAction implements Action {

        public boolean run (TelemetryPacket t) {
            breadBot.intake.stop();
            return false;
        }

    }

    public static class StopTransferAction implements Action {

        public boolean run (TelemetryPacket t) {
            breadBot.transfer.stop();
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


    public static class BackTransferAction implements Action {
        public BackTransferAction() {}


        public boolean run (@NonNull TelemetryPacket t) {

            breadBot.transfer.spitOut();
            breadBot.intake.spinUp();


            return false;
        }
    }


    public static class OpenGateAction implements Action {

        public boolean run (TelemetryPacket t) {
            breadBot.transfer.openGate();
            return false;
        }
    }


    public static class ShootAction implements Action {

        boolean firstTime = true;
        boolean fired = false;

        double startTime;
        double fireTime;
        double currTime;

        boolean closeAtEnd = true;

        int id;

        public ShootAction (boolean closeAtEnd, int id) {
            this.closeAtEnd = closeAtEnd;
            this.id = id;
        }

        public boolean run (TelemetryPacket t) {
            // ok technically nothing should happen before start but this is setup

            t.put("id", id);

            if(!breadBot.shooter.isAtSpeed() && firstTime) {
                breadBot.transfer.stop();
                t.addLine("spinning");
                return true;
            }


            if(!breadBot.transfer.isBallDetected() && firstTime) {
                t.addLine("coloring");
                breadBot.transfer.spinUp();
                return true;
            }

            if(firstTime) {
                t.addLine("starting");
                breadBot.transfer.stop();
                firstTime = false;
                startTime = AutoActions.deltaTimer.milliseconds();
                return true;
            }

            currTime = AutoActions.deltaTimer.milliseconds();

            t.put("time", currTime - startTime);

            if(currTime - startTime < 35) {
                t.addLine("stopping");
                AutoActions.breadBot.transfer.stop();

                return true;
            }

            if(breadBot.shooter.isAtSpeed() && !fired) {
                t.addLine("shooting");
                AutoActions.breadBot.transfer.spinUp();
                return true;
            }

            if(!fired) {
                breadBot.transfer.stop();
                fired = true;
                fireTime = AutoActions.deltaTimer.milliseconds();
                return true;
            }

            if(currTime - fireTime > 35) {

                t.addLine("closing");
                breadBot.transfer.stop();

                if(closeAtEnd) {
                    AutoActions.breadBot.transfer.closeGate();
                }


                return false;
            }

            t.addLine("idfk");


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
