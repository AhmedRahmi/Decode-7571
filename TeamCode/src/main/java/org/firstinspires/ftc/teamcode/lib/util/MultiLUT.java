package org.firstinspires.ftc.teamcode.lib.util;

import java.util.ArrayList;


// defunct class idrk if it works? maybe it does!
public class MultiLUT {


    private final ArrayList<Double> keys = new ArrayList<>(0);
    private final ArrayList<Double>[] values;

    public MultiLUT(int numValues) {
        values = new ArrayList[numValues];

        for(int i = 0; i < numValues; i++) {
            values[i] = new ArrayList<Double>();
        }
    }

    public void add (double key, double ... values) {
        if(!(keys.isEmpty()) && key < keys.get(keys.size()-1)) {
            throw new IllegalArgumentException("keys cannot be decreasing");
        }

        keys.add(key);

        for(int i = 0; i < values.length; i++) {
            this.values[i].add(values[i]);
        }
    }

    public double getValue (double key, int id) {
        if(key < keys.get(0)) {
            return values[id].get(0);
        }

        for(int i = 0; i < keys.size(); i++) {
            if(key > keys.get(i)) {
                 return MathUtils.map(key, keys.get(i-1), values[id].get(i-1), keys.get(i), values[id].get(i));
            }
        }

        return values[id].get(values[id].size()-1);
    }


}
