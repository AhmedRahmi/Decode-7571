package org.firstinspires.ftc.teamcode.lib.util;

import com.qualcomm.robotcore.hardware.VoltageSensor;

public class CachingVoltageSensor {

    private double value = 12;
    private boolean hasBeenPolled = false;

    private VoltageSensor sensor;


    public CachingVoltageSensor(VoltageSensor sensor) {
        this.sensor = sensor;
    }


    public double getVoltage() {

        if(hasBeenPolled) {
            return value;
        }

        hasBeenPolled = true;
        value = sensor.getVoltage();

        if(value < 10.5) {
            value = 10.5;
        }

        return value;
    }


    public void newLoop() {
        hasBeenPolled = false;
    }


    public VoltageSensor getSensor() {
        return sensor;
    }



}
