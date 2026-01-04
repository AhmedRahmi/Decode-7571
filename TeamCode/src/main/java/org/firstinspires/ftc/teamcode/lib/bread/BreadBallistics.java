package org.firstinspires.ftc.teamcode.lib.bread;

public class BreadBallistics {
    // cleanest code ever known to man >w<

    // from regression x/sqrt(bx-a) for velo
    private static double veloB = 0.0383324;
    private static double veloA = 1.04426;

    // from regression sqrt(bx-a) for time, these are different because the flywheel isnt 100% efficient and our math isnt 100% correct

    private static double timeB = 0.0258734;
    private static double timeA = 1.41082;

    public static double getFlywheelVelocityStationary (double distance) {
        if(distance < 70) distance = 70;
        if(distance > 170) distance = 170;

        return (distance)/(Math.sqrt(veloB * distance - veloA));
    }

    public static double getFlightTimeStationary (double distance) {
        if(distance < 70) distance = 70;
        if(distance > 170) distance = 170;

        return Math.sqrt(timeB * distance - timeA);
    }

    public static double getXVelocityStationary(double distance) {
        return distance/getFlightTimeStationary(distance);
    }


    public static double[] getEffectiveTrajectoryAtSpeed (double actualDistance, double botSpeed) {
        double distance = actualDistance;
        double time = 0;

        for(int i = 0; i < 4; i++) {
            double time1 = getFlightTimeStationary(distance);
            double distance1 = actualDistance + time1 * botSpeed;

            double time2 = getFlightTimeStationary(distance1);
            double distance2 = actualDistance + time2 * botSpeed;

            distance = (distance1+distance2) * 0.5;
            time = (time1+time2) * 0.5;
        }

        return new double[] {distance, time};
    }
}
