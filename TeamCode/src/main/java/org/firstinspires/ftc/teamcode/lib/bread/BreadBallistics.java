package org.firstinspires.ftc.teamcode.lib.bread;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import org.firstinspires.ftc.teamcode.lib.util.VectorBilinearInterpolationMap;

public class BreadBallistics {
    // cleanest code ever known to man >w<

    // from regression x/sqrt(bx-a) for velo
    private static double veloB = 0.0381942;
    private static double veloA = 0.523098;

    // from regression sqrt(bx-a) for time, these are different because the flywheel isnt 100% efficient and our math isnt 100% correct

    private static double timeB = 0.0258734;
    private static double timeA = 1.41082;


    private static VectorBilinearInterpolationMap goalPoseMap = new VectorBilinearInterpolationMap(
            new double[] {-72,-30, 0, 30, 72},
            new double[] {-72,-40, 0, 30, 72},

            new Vector2d[][] {
                    {new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0)},
                    {new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0)},
                    {new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0), new Vector2d(0,0)},
                    {new Vector2d(-3,0), new Vector2d(-3,0), new Vector2d(-3,0), new Vector2d(-1,0), new Vector2d(0,0)},
                    {new Vector2d(-6,0), new Vector2d(-6,0), new Vector2d(-6,0), new Vector2d(-6,0), new Vector2d(-6,0)},

            }
    );

    public static Vector2d getGoalOffset (Pose2d botPose) {
        return goalPoseMap.compute(botPose.position.x, botPose.position.y);
    }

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
        // I will not be going over derivation but this is the solution to a quadratic
        // the denominator simplifies to 2, and therefor its just like * 0.5
        // I derived this by inverting both functions, setting them equal to eachother, then solving
        // I sincerely apologize for you if you haven't gotten to alg2 or precalc,
        // there is no way to make math code simpler or more readable than it is

        if(actualDistance < 70) actualDistance = 70;
        if(actualDistance > 170) actualDistance = 170;

        double time = timeB * 0.5 * (botSpeed + Math.sqrt(botSpeed*botSpeed- 4 / timeB * (timeA/timeB - actualDistance)));

        double distance = actualDistance + time * botSpeed;


        if(Double.isNaN(distance) || Double.isNaN(time)) {
            return new double[] {actualDistance, getFlightTimeStationary(actualDistance)};
        }




        return new double[] {distance, time};
    }
}
