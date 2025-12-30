package org.firstinspires.ftc.teamcode.lib.util;

public interface ExponentialSmoother<T> {
    public void initialize(T initialValue, double time);
    public void update (T value, double time);
    public T getValue();
}
