package org.firstinspires.ftc.teamcode.lib.bread;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.util.ElapsedTime;

public class AutoActions {

    public static BreadBot breadBot;

    public static String shootStatusExit = "";
    public static String stateHistory = "";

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
//            breadBot.transfer.updateBallScore();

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
        double power = 1;
        public SpinUpIntakeAction () {}
        public SpinUpIntakeAction (double power) {
            this.power = power;
        }

        public boolean run (TelemetryPacket t) {
            breadBot.intake.spinUp(power);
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

    public static class CloseGateAction implements Action {

        public boolean run (TelemetryPacket t) {
            breadBot.transfer.closeGate();
            breadBot.transfer.stop();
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
            t.put("sensor dist", breadBot.transfer.range);

            currTime = AutoActions.deltaTimer.milliseconds();

            if(!fired) {

                if (!breadBot.shooter.isAtSpeed() && firstTime) {
                    breadBot.transfer.stop();
                    t.addLine("spinning");
                    return true;
                }


                if (!breadBot.transfer.isBallDetected() && firstTime) {
                    t.addLine("coloring");
                    breadBot.transfer.spinUp();
                    return true;
                }

                if (firstTime) {
                    t.addLine("starting");
                    breadBot.transfer.stop();
                    firstTime = false;
                    startTime = AutoActions.deltaTimer.milliseconds();
                    return true;
                }



                t.put("time", currTime - startTime);

                if (currTime - startTime < 35) {
                    t.addLine("stopping");
                    AutoActions.breadBot.transfer.stop();

                    return true;
                }

                if (breadBot.shooter.isAtSpeed() && breadBot.transfer.isBallDetected() && !fired) {
                    t.addLine("shooting");
                    AutoActions.breadBot.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
                    return true;
                }

                if (!fired) {
                    breadBot.transfer.stop();
                    fired = true;
                    fireTime = AutoActions.deltaTimer.milliseconds();
                    return true;
                }

            }

            if(currTime - fireTime < 35) {

                t.addLine("closing");
                breadBot.transfer.stop();

                if(closeAtEnd) {
                    AutoActions.breadBot.transfer.closeGate();
                }


                return true;
            }

            t.addLine("idfk");


            return false;
        }

    }


    public static class ShootAllAction implements Action {


        int id;
        int numFired = 0;

        double transferEndTime;
        double shootEndTime;
        double spinUpEndTime;
        double threshold;

        boolean firstResetTime = false;

        double shootStartTime;


        boolean firstTime = true;

        enum States {
                TRANSFERRING,
                WAIT_FOR_TRANSFER,
                WAIT_FOR_SHOOTER,
                SHOOTING,
                RESETTING
        }

        States state = States.WAIT_FOR_SHOOTER;

        public ShootAllAction(int id) {
            this.id = id;
        }

        public ShootAllAction(int id,double threshold) {
            this.id = id;
            this.threshold = threshold;
        }

//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            double currTime = deltaTimer.milliseconds();
//
//            if(firstTime) {
//                firstTime = false;
//                shootStartTime = currTime;
//                return true;
//            }
//
//            if(!breadBot.transfer.isBallDetected(0.2)) {
//                breadBot.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
//            } else {
//                if(breadBot.shooter.isAtSpeed()) {
//                    breadBot.transfer.spinUp();
//                } else {
//                    breadBot.transfer.stop();
//                }
//            }
//
//            if(currTime - shootStartTime < 2300) {
//                return true;
//            }
//
//            return false;
//        }


        public boolean run (TelemetryPacket t) {
            // ok technically nothing should happen before start but this is setup

            double currTime = deltaTimer.milliseconds();


            t.put("ballNum", numFired);
            t.put("state", state);
            t.put("shoot status", shootStatusExit);
            t.put("state history", stateHistory);

            // it happened once I dont want it to happen again

//            if(numFired >= 3 && state != States.RESETTING) {
//                return false; // what the fuck
//            }

            if(state == States.WAIT_FOR_SHOOTER) {

                if(firstTime) {
                    AutoActions.shootStatusExit += "/ ";
                    AutoActions.stateHistory += "/ ";
                    firstTime = false;
                    breadBot.shooter.spinUp(breadBot.shooter.targetVel + 2.5);
                }

                if(!breadBot.shooter.isAtSpeed()) {
                    breadBot.transfer.stop();
                    return true;
                }

                breadBot.transfer.spinUp(0.41);
                spinUpEndTime = currTime;
                state = States.TRANSFERRING;
                AutoActions.stateHistory += "WS T ";

                return true;
            }

            if(state == States.TRANSFERRING) {
                t.put("time", currTime - spinUpEndTime);
                if(currTime - spinUpEndTime > 1000) {
                    AutoActions.shootStatusExit += "X ";
                    t.put("shoot status", shootStatusExit);
                    breadBot.transfer.stop();
                    return false;
                }


                if(!breadBot.transfer.isBallDetected(0.4)) {
                    breadBot.transfer.spinUp(0.41);
                    return true;
                }

                breadBot.transfer.stop();
                state = States.WAIT_FOR_TRANSFER;
                transferEndTime = currTime;
                AutoActions.stateHistory += "WT ";

                return true;
            }

            if(state == States.WAIT_FOR_TRANSFER) {
                breadBot.transfer.stop();

                if(currTime - transferEndTime < 100) {
                    breadBot.transfer.stop();
                    return true;
                }

                breadBot.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
                state = States.SHOOTING;
                AutoActions.stateHistory += "S ";


                return true;
            }

            if(state == States.SHOOTING) {
                if(breadBot.shooter.isAtSpeed(threshold)) {
                    shootStartTime = currTime;
                    breadBot.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
                    return true;
                }

//                if(numFired < 2) { breadBot.transfer.stop(); }

                state = States.RESETTING;
                shootEndTime = currTime;

                firstResetTime = true;

                AutoActions.stateHistory += "R ";

                return true;
            }


            if(state == States.RESETTING) {

                if(numFired == 3) { breadBot.transfer.spinUp(); }

                if(firstResetTime) {
                    AutoActions.shootStatusExit += "F ";
                    firstResetTime = false;
                    numFired ++;
                    return true;
                }

                if(currTime - shootEndTime < 25) {
                    return true;
                }

                if(numFired < 3) {
                    breadBot.transfer.stop();
                    state = States.WAIT_FOR_SHOOTER;
            }

                if(numFired == 1) {
                    breadBot.shooter.spinUp(breadBot.shooter.targetVel - 2.5);
                }


                breadBot.transfer.spinUp();

                if(numFired >= 3 && currTime - shootEndTime > 300 && !breadBot.transfer.isBallDetected()) {
                    breadBot.transfer.spinUp();

                    AutoActions.shootStatusExit += "D ";
                    t.put("shoot status", shootStatusExit);


                    return false;
                }


                return true;
            }

            throw new IllegalStateException("No recognized state was given");
//            return true;

        }

    }


    public static class ShootActionTeleOp implements Action {



        double threshold = 1.5;

        boolean isFiring = false;

        boolean firstTime = true;
        double startTime = 0;


        public ShootActionTeleOp () {}
        public ShootActionTeleOp (double threshold) {
            this.threshold = threshold;

        }

        public boolean run(TelemetryPacket t) {

            if(firstTime) {
                startTime = deltaTimer.milliseconds();
                firstTime = false;
            }

            if(deltaTimer.milliseconds() - startTime > 1500) {
                return false;
            }

            if(breadBot.shooter.isAtSpeed() || breadBot.transfer.isShooting()) {

                if(breadBot.transfer.isBallDetected(threshold) || breadBot.transfer.isShooting()) {

                    if(!isFiring) isFiring = true;

                    breadBot.transfer.passToShooter(deltaTimer.milliseconds());
                } else {

                    if (isFiring) {
                        isFiring = false;
                        breadBot.transfer.stop();
                        return false;
                    }

                    breadBot.transfer.cancelShot();
                    breadBot.transfer.spinUp();
                }

            } else {

                if (isFiring) {
                    isFiring = false;
                    breadBot.transfer.stop();
                    return false;
                }

                if(!breadBot.transfer.isBallDetected()) {
                    breadBot.transfer.spinUp(BreadConstants.CONVEYOR_SLOW);
                } else {
                    breadBot.transfer.stop();
                }
//                        bread.transfer.closeGate();
                breadBot.transfer.cancelShot();

            }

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
