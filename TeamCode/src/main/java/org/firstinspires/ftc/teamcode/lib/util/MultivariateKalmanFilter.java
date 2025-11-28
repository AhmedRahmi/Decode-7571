package org.firstinspires.ftc.teamcode.lib.util;

import org.ejml.data.DMatrixRMaj;

public class MultivariateKalmanFilter {

    DMatrixRMaj F;
    DMatrixRMaj H;
    DMatrixRMaj B;
    DMatrixRMaj x;
    DMatrixRMaj P;
    DMatrixRMaj Q;
    DMatrixRMaj S;
    DMatrixRMaj R;
    DMatrixRMaj K;
    DMatrixRMaj y;
    DMatrixRMaj u;
    DMatrixRMaj z;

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

        public Builder() {}

        public void setState (DMatrixRMaj x) {
            this.x = x;
        }

        public void setP (DMatrixRMaj P) {
            this.P = P;
        }

        public void setQ (DMatrixRMaj Q) {
            this.Q = Q;
        }

        public void setF (DMatrixRMaj F) {
            this.F = F;
        }

        public void setH (DMatrixRMaj H) {
            this.H = H;
        }

        public void setR (DMatrixRMaj R) {
            this.R = R;
        }

        public void setB (DMatrixRMaj B) {
            this.B = B;
        }


        public MultivariateKalmanFilter build () {
            return new MultivariateKalmanFilter(this);
        }
    }
}
