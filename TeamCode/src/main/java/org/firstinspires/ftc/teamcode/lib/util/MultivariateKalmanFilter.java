package org.firstinspires.ftc.teamcode.lib.util;

import org.ejml.MatrixDimensionException;
import org.ejml.data.DMatrixRMaj;

public class MultivariateKalmanFilter {


    // I apologize, theres no understanding this class w/o understanding KF math
    // rlabbe has a great jupyter notebook on it, look for on github
    // maybe ill write docs 4 ts
    DMatrixRMaj F;

    DMatrixRMaj H;
    DMatrixRMaj B;
    DMatrixRMaj x;
    DMatrixRMaj temp_x;
    DMatrixRMaj P;
    DMatrixRMaj Q;
    DMatrixRMaj S;
    DMatrixRMaj S_inv;

    DMatrixRMaj R;
    DMatrixRMaj K;
    DMatrixRMaj temp_K;
    DMatrixRMaj y;
    DMatrixRMaj u;
    DMatrixRMaj z;
    DMatrixRMaj temp_z;

    DMatrixRMaj temp_HP;

    public MultivariateKalmanFilter (Builder builder) {
        this.F = builder.F;
        this.H = builder.H;

        this.x = builder.x;
        this.P = builder.P;
        this.Q = builder.Q;

        this.R = builder.R;
        this.S = new DMatrixRMaj();

    }

    public static class Builder {
        public DMatrixRMaj F;
        public DMatrixRMaj H;
        public DMatrixRMaj x;
        public DMatrixRMaj P;
        public DMatrixRMaj Q;
        public DMatrixRMaj R;
        public DMatrixRMaj B;


        boolean hasSetF = false;
        boolean hasSetH = false;

        int stateSize = -1;
        int measurementSize = -1;
        public Builder() {}


        public MultivariateKalmanFilter.Builder setF (DMatrixRMaj F) {
            this.F = F;

            stateSize = F.numCols;
            hasSetF = true;
            return this;
        }

        public MultivariateKalmanFilter.Builder setH (DMatrixRMaj H) {
            this.H = H;

            if (!hasSetF) {
                throw new NullPointerException("F should be set before H");
            }

            if(stateSize != H.numCols) {
                throw new MatrixDimensionException("H should have measurementSize columns x stateSize rows");
            }

            measurementSize = H.numRows;
            hasSetH = true;
            return this;
        }

        public MultivariateKalmanFilter.Builder setState (DMatrixRMaj x) {
            this.x = x;
            return this;
        }

        public MultivariateKalmanFilter.Builder setP (DMatrixRMaj P) {
            this.P = P;
            return this;
        }

        public MultivariateKalmanFilter.Builder setQ (DMatrixRMaj Q) {
            this.Q = Q;
            return this;
        }

        public MultivariateKalmanFilter.Builder setR (DMatrixRMaj R) {
            this.R = R;
            return this;
        }

        public MultivariateKalmanFilter.Builder setB (DMatrixRMaj B) {
            this.B = B;
            return this;
        }


        public MultivariateKalmanFilter build () {
            return new MultivariateKalmanFilter(this);
        }

        public MultivariateKalmanFilter defaults () {


            return new MultivariateKalmanFilter.Builder()
                    .setF(new DMatrixRMaj(new double[][] {
                            {0.1, 0.2, 0.3},
                            {0.2, 0.1, 0.1},
                            {0.3, 0.2, 0.3}
                    }))
                    .build();
        }
    }
}
