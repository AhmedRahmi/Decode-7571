package org.firstinspires.ftc.teamcode.lib.util;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.linearOpMode;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.BNO055IMUNew;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ImuOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

/**
 * @brief Basic abstraction for the BNO055 imu
 */
public class Imu {
    private IMU imu;

    private Orientation lastAngles = new Orientation();
    private double currAngle = 0.0;

    public Imu(IMU imu) {
        this.imu = imu;
         IMU.Parameters params = new IMU.Parameters(
                 new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, RevHubOrientationOnRobot.UsbFacingDirection.UP)
         );

        // params here...


        this.imu.initialize(params);
    }

    /**
     * @brief returns angle of the imu in radians
     *
     * @return radians
     */
    public float getAngleRadians(){
        return this.imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.RADIANS).firstAngle;
    }

    /**
     * @brief returns angle of the imu in degrees
     *
     * @return degrees
     */

    public double getAngleDegrees() {
        return this.imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES).firstAngle;

    }

    public void resetAngle(){

        lastAngles = imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX,AngleUnit.DEGREES);
        currAngle = 0;
    }

    public double getAngle(){
        Orientation orientation = imu.getRobotOrientation(AxesReference.INTRINSIC,AxesOrder.ZYX,AngleUnit.DEGREES);
        double deltaAngle = orientation.firstAngle - lastAngles.firstAngle;

        if (deltaAngle > 180){
            deltaAngle -=360;
        }else if (deltaAngle <=-180){
            deltaAngle +=360;
        }
        currAngle += deltaAngle;
        lastAngles = orientation;
        return currAngle;
    }


}