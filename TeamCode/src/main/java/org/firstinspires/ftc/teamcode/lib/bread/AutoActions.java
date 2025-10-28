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

//    // SERVO actions
//
//    public static class SetSpinPos implements Action {
//
//        double spinPos = 0;
//
//        public SetSpinPos (double spinPos) {
//            this.spinPos = spinPos;
//        }
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            AutoActions.breadBot.hand.setSpinPos(spinPos);
//
//            return false;
//        }
//    }
//
//    public static class SetWristWall implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            AutoActions.breadBot.hand.pickWallSpeci();
//
//            return false;
//        }
//    }
//
//    public static class SetWristFloor implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            AutoActions.breadBot.hand.setPickUpFloor();
//
//            return false;
//        }
//    }
//
//    public static class SetClaw implements Action {
//
//        boolean isOpen;
//
//        public SetClaw (boolean isOpen) {
//            this.isOpen = isOpen;
//        }
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//
//            if(isOpen) {
//                AutoActions.breadBot.hand.unclamp();
//            } else {
//                AutoActions.breadBot.hand.clamp();
//            }
//
//            return false;
//        }
//    }
//
//    public static class SetHandDepoBasket implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            AutoActions.breadBot.hand.setDepoSample();
//
//            return false;
//        }
//    }
//
//    public static class SetHandDepoSpeci implements Action {
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            AutoActions.breadBot.hand.setDepoSpeci();
//
//            return false;
//        }
//    }
//
//
//    // AA actions
//
//    public static class SetRestingAngle implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.arm.bringHome();
//
//                firstRun = false;
//                return true;
//            }
//
//            if(!AutoActions.breadBot.arm.checkIfHome()) {
//                return true;
//            }
//
//            return false;
//        }
//    }
//
//    public static class SetBasketAngle implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.arm.raiseAngleAdjusterUp(true);
//
//                firstRun = false;
//                return true;
//            }
//
//            if(AutoActions.breadBot.arm.isBusy()) {
//                return true;
//            }
//
//            return false;
//        }
//    }
//
//    public static class SetSpeciAngle implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.arm.raiseAngleAdjusterUp(false);
//
//                firstRun = false;
//                return true;
//            }
//
//            if(AutoActions.breadBot.arm.isBusy()) {
//                return true;
//            }
//
//            return false;
//        }
//    }
//
//
//    // SLIDES actions
//
//    public static class SetSlidesExtended implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.slidesSystem.raiseSlidesUp(2, true);
//
//                firstRun = false;
//                return true;
//            }
//
//            if(AutoActions.breadBot.slidesSystem.areSlidesExtended()) {
//                return true;
//            }
//
//            return false;
//        }
//    }
//
//    public static class SetSlidesSpeci implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.slidesSystem.raiseSlidesUp(2, false);
//
//                firstRun = false;
//                return true;
//            }
//
//            if(AutoActions.breadBot.slidesSystem.areSlidesExtended()) {
//                return true;
//            }
//
//            return false;
//        }
//    }
//
//    public static class SetSlidesHome implements Action {
//        boolean firstRun = true;
//
//        @Override
//        public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//
//            if(firstRun) {
//                AutoActions.breadBot.slidesSystem.bringHome();
//
//                firstRun = false;
//                return true;
//            }
//
//            if(!AutoActions.breadBot.slidesSystem.areSlidesHome()) {
//                return true;
//            }
//
//            return false;
//        }
//    }

}
