package org.firstinspires.ftc.teamcode.pedroauto;

import android.graphics.Canvas;
import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The webcam, reporting where each hub tag cluster is relative to the robot's center.
 * The camera mount and focus are read from AutoAim (same physical camera), nothing there is changed.
 * Finds nothing if no webcam is plugged in.
 */
class HubCamera {
    static class Sighting {
        String name;
        double forward, left; // inches from the robot's center, level with the floor
        double height;        // inches above the camera
        long frameNanos;

        double range() {
            return Math.hypot(forward, left);
        }

        /** Right of where the camera looks, inches. */
        double cameraRight() {
            return AutoConfig.CAMERA_FACES_BACK ? left : -left;
        }

        /** Direction from the intake side in degrees, positive = left. */
        double bearing() {
            return Math.toDegrees(Math.atan2(left, forward));
        }
    }

    // Frames per second sent to FTC Dashboard, kept low because streaming uses CPU and WiFi
    private static final int STREAM_FPS = 5;

    private AprilTagProcessor aprilTag;
    private VisionPortal portal;
    private boolean focused;

    HubCamera(HardwareMap hardwareMap) {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null || !webcam.isAttached()) return;

        aprilTag = new AprilTagProcessor.Builder().build();
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(new Rotate())
                .addProcessor(aprilTag)
                .build();
        // Without this the dashboard keeps showing the last picture another OpMode sent
        FtcDashboard.getInstance().startCameraStream(portal, STREAM_FPS);
    }

    String status() {
        if (portal == null) return "NO CAMERA, running on encoders only";
        return portal.getCameraState().toString();
    }

    /** Clusters in the newest frame, empty if there is no new frame. */
    List<Sighting> read() {
        if (portal == null || portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return Collections.emptyList();
        }
        if (!focused) {
            focused = true;
            aprilTag.setDecimation(1); // reads the tags from furthest away
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            if (AutoAim.FOCUS >= 0 && focus.isModeSupported(FocusControl.Mode.Fixed)) {
                focus.setMode(FocusControl.Mode.Fixed);
                focus.setFocusLength(Math.max(focus.getMinFocusLength(),
                        Math.min(focus.getMaxFocusLength(), AutoAim.FOCUS)));
            }
        }

        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) return Collections.emptyList();

        double pitch = Math.toRadians(AutoAim.CAMERA_PITCH_DEG);
        List<Sighting> sightings = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) continue;
            Sighting s = new Sighting();
            s.name = ((AprilTagClusterDetection) detection).metadata.name;
            double right = (AutoConfig.MIRROR_X ? -detection.ftcPose.x : detection.ftcPose.x) + AutoAim.CAMERA_RIGHT;
            s.left = -right;
            // Undo the camera's upward tilt
            s.forward = detection.ftcPose.y * Math.cos(pitch) - detection.ftcPose.z * Math.sin(pitch)
                    + AutoAim.CAMERA_FORWARD;
            // A rear camera sees everything turned half way round from the intake's point of view
            if (AutoConfig.CAMERA_FACES_BACK) {
                s.forward = -s.forward;
                s.left = -s.left;
            }
            s.height = detection.ftcPose.y * Math.sin(pitch) + detection.ftcPose.z * Math.cos(pitch);
            s.frameNanos = detection.frameAcquisitionNanoTime;
            sightings.add(s);
        }
        return sightings;
    }

    void close() {
        if (portal == null) return;
        FtcDashboard.getInstance().stopCameraStream();
        portal.close();
    }

    /** The picture comes out upside down on the robot, turn it before tag detection. */
    private static class Rotate implements VisionProcessor {
        @Override
        public void init(int width, int height, CameraCalibration calibration) {
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            Core.flip(frame, frame, -1);
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        }
    }
}
