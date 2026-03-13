package org.firstinspires.ftc.teamcode.lib.util;

import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.util.Range;

public class VectorBilinearInterpolationMap {

    double[] xs;
    double[] ys;


    double minX;
    double maxX;
    double minY;
    double maxY;


    Vector2d[][] vectors;


    // breaks when the x and y arent sorted >w<, sooooo cleanup later ugh
    public VectorBilinearInterpolationMap (double[] xs, double[] ys, Vector2d[][] vectors) {
        this.vectors = vectors;
        this.xs = xs;
        this.ys = ys;


        minX = xs[0];
        minY = ys[0];

        maxX = xs[xs.length-1];
        maxY = ys[ys.length-1];
    }


    public Vector2d compute (double x, double y) {
        x = Range.clip(x, minX, maxX);
        y = Range.clip(y, minY, maxY);

        double tx = 0, ty = 0;
        int ix = 0, iy = 0;

        for(int i = 0; i < xs.length-1; i ++) {
            if(x > xs[i]) {
                tx = (x - xs[i]) / (xs[i] - xs[i+1]);
                ix = i;
            }

            else {break;}
        }

        for(int i = 0; i < ys.length-1; i ++) {
            if(y > ys[i]) {
                ty = (y - ys[i]) / (ys[i] - ys[i+1]);
                iy = i;
            }

            else {break;}
        }


        double x1 = vectors[ix][iy].x + (vectors[ix+1][iy].x - vectors[ix][iy].x) * tx;
        double y1 = vectors[ix][iy].y + (vectors[ix+1][iy].y - vectors[ix][iy].y) * tx;

        double x2 = vectors[ix][iy+1].x + (vectors[ix+1][iy+1].x - vectors[ix][iy+1].x) * tx;
        double y2 = vectors[ix][iy+1].y + (vectors[ix+1][iy+1].y - vectors[ix][iy+1].y) * tx;

        return new Vector2d(
                x1 + (x2 - x1) * ty,
                y1 + (y2 - y1) * ty
        );
    }
}
