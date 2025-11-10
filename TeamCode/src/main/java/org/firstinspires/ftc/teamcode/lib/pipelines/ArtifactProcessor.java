package org.firstinspires.ftc.teamcode.lib.pipelines;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Rect;

public class ArtifactProcessor implements VisionProcessor {

    Mat rMat = new Mat();
    Mat gMat = new Mat();
    Mat bMat = new Mat ();

    Mat redSubmat = new Mat();
    Mat greenSubmat = new Mat();
    Mat blueSubmat = new Mat();


    Rect rectLeft = new Rect (1, 200, 426, 279); // right
    Rect rectMiddle = new Rect (457, 200, 366, 279); // middle
    Rect rectRight = new Rect (853, 200, 426, 279); // left

    public double scoreLeft;
    public double scoreMiddle;
    public double scoreRight;

    public boolean isReady;
    public ArtifactProcessor() {}

   
    @Override
    public void init(int width, int height, CameraCalibration cameraCalibration){}

    @Override
    public Object processFrame (Mat frame, long captureTimeNS) {
        if(!isReady) {return null;}


        Core.extractChannel(frame,gMat, 2);
        Core.extractChannel(frame, rMat, 1);
        Core.extractChannel(frame, bMat, 0);

        scoreLeft   = getArtifactColor(rMat,gMat,bMat,rectLeft);
        scoreMiddle = getArtifactColor(rMat,gMat,bMat,rectMiddle);
        scoreRight  = getArtifactColor(rMat,gMat,bMat,rectRight);

        return null;
    }

    private double getArtifactColor (Mat redInput, Mat greenInput, Mat blueInput, Rect area) {
        redSubmat = redInput.submat(area);
        blueSubmat = blueInput.submat(area);
        greenSubmat = greenInput.submat(area);

        double value = Core.mean(greenSubmat).val[0] - (Core.mean(redSubmat).val[0] + Core.mean(blueSubmat).val[0]) * 0.5;

        return value;
    }



    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        Paint rectPaint = new Paint();
        rectPaint.setColor(Color.RED);
        rectPaint.setStyle(Paint.Style.STROKE);
        rectPaint.setStrokeWidth(scaleCanvasDensity * 4);

        canvas.drawRect(makeGraphicsRect(rectLeft, scaleBmpPxToCanvasPx), rectPaint);
        canvas.drawRect(makeGraphicsRect(rectMiddle, scaleBmpPxToCanvasPx), rectPaint);
        canvas.drawRect(makeGraphicsRect(rectRight, scaleBmpPxToCanvasPx), rectPaint);
    }

    private android.graphics.Rect makeGraphicsRect(Rect rect, float scaleBmpPxToCanvasPx) {
        int left = Math.round(rect.x * scaleBmpPxToCanvasPx);
        int top = Math.round(rect.y * scaleBmpPxToCanvasPx);
        int right = left + Math.round(rect.width * scaleBmpPxToCanvasPx);
        int bottom = top + Math.round(rect.height * scaleBmpPxToCanvasPx);

        return new android.graphics.Rect(left, top, right, bottom);
    }

}
