package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Canvas;
import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import org.opencv.core.Core;
import org.opencv.core.Mat;

import java.util.ArrayDeque;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/**
 * Turns the robot to face the hub. The webcam only decides which gyro heading to face, and the
 * gyro does the actual turning, so slow or dropped camera frames don't make the robot wobble.
 * Works without a webcam plugged in, it just never finds a target.
 */
@Config
public class AutoAim {
    // Everything here shows up in FTC Dashboard under Configuration > AutoAim and changes live.
    // Copy good values back into this file.

    // Turning, tune with the "Aim Turn Tuner" OpMode (no camera needed)
    public static double KP = 0.012;
    public static double KD = 0.0005;
    public static double KS = 0.10;     // power that just barely gets the robot turning
    public static double MAX_TURN = 0.6;
    public static double TOLERANCE_DEG = 1.5;
    public static double MAX_AIMED_RATE = 10; // degrees/second

    // Camera mount, measured from the robot's center (inches, degrees)
    public static double CAMERA_FORWARD = 2.83465;
    public static double CAMERA_RIGHT = 0;
    public static double CAMERA_PITCH_DEG = 37; // positive = tilted up, the tags are 37-43 up from our shooting spots
    // Final correction if shots miss to one side, positive = aim further left
    public static double AIM_TRIM_DEG = 0;

    // Driving to the shooting distance, from the robot's center to the hub's tags (inches).
    // Park where shots go in, read aimDistance on the dashboard and put it here
    public static double SHOOT_DISTANCE = 48;
    public static double DISTANCE_TOLERANCE = 2;
    public static double DRIVE_KP = 0.03;
    public static double DRIVE_KS = 0.06;    // power that just barely gets the robot moving
    public static double MAX_DRIVE = 0.4;
    // Only drives once facing the hub within this, so it doesn't drive off sideways
    public static double DRIVE_AIM_DEG = 15;

    // Tag IDs: RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45
    // Part of a name works too, empty = whichever cluster is closest to straight ahead
    public static String TARGET = "";
    public static double TARGET_TIMEOUT_SECONDS = 1.5;
    // 1 reads the tags from furthest away, 2 or 3 is faster
    public static double DECIMATION = 1;

    // Hub tip detection, used by ReverseShootingAuto. The camera can't see the hub's tags before it tips,
    // they move while it tips and are still afterwards, so it has tipped once a tag is seen holding still.
    // A tag is still while it stays within this many inches of one spot. Compare hubMovement on the dashboard
    public static double TIP_STILL_INCHES = 1;
    // It has to stay still this long, so a pause partway through the tip doesn't count
    public static double TIP_HOLD_SECONDS = 0.5;
    // Only watches tags this close to straight ahead, so the hub next to ours isn't mistaken for it
    public static double TIP_MAX_BEARING_DEG = 20;

    // Logitech C615. Fixed focus so it never hunts mid match, negative = autofocus.
    // Sharp from 0 to 68 in steps of 17, its autofocus sometimes stops at a blurry 85
    public static double FOCUS = 34;
    // 0 = automatic. If tags blur while turning try 8
    public static int EXPOSURE_MS = 0;
    public static int GAIN = -1; // -1 = leave alone, raise it if a short exposure is too dark
    // Frames per second sent to FTC Dashboard, kept low because streaming uses CPU and WiFi
    private static final int STREAM_FPS = 5;

    private static final double HISTORY_SECONDS = 1;
    private static final double RATE_SECONDS = 0.05;
    // Stops driving when the last distance is older than this, it's only measured on camera frames
    private static final double DISTANCE_TIMEOUT_SECONDS = 0.25;
    // Losing the tags for longer than this restarts the TIP_HOLD_SECONDS count
    private static final double TIP_MAX_GAP_SECONDS = 0.25;

    private final Drive drive;
    private AprilTagProcessor aprilTag;
    private VisionPortal portal;
    private double appliedDecimation, appliedFocus;
    private int appliedExposure, appliedGain;
    private boolean settingsApplied;

    // Recent gyro readings as {seconds, unwrapped heading}, to look up the heading when a frame was taken
    private final ArrayDeque<double[]> history = new ArrayDeque<>();
    private final long startNanos = System.nanoTime();
    private double heading, rate, now;

    private boolean hasTarget, fromCamera;
    private double targetHeading, targetTime, distance, bearing;
    private String targetName = "none";

    // Each cluster is watched separately
    private final Map<String, HubEnd> hubEnds = new HashMap<>();
    private boolean watchingHub, hubTipped;
    private double hubMovement, hubStillSeconds;
    private String hubName = "none";

    private static class HubEnd {
        double x, y, z; // the spot it is being still around
        double stillSince, lastSeen;
    }

    public AutoAim(HardwareMap hardwareMap, Drive drive, boolean useCamera) {
        this.drive = drive;
        heading = drive.getHeading();
        if (!useCamera) return;

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null || !webcam.isAttached()) return;

        // No lens calibration, the SDK default is close enough for aiming (it logs a warning)
        aprilTag = new AprilTagProcessor.Builder().build();
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(new Rotate())
                .addProcessor(aprilTag)
                .build();
        FtcDashboard.getInstance().startCameraStream(portal, STREAM_FPS);
    }

    /**
     * The C615's picture comes out upside down on the robot. This runs before the AprilTag processor,
     * which gets the same frame, so it and the stream see the picture turned the right way up.
     */
    private static class Rotate implements VisionProcessor {
        @Override
        public void init(int width, int height, CameraCalibration calibration) {
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            Core.flip(frame, frame, -1); // -1 flips both ways = turn 180
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        }
    }

    private double seconds(long nanos) {
        return (nanos - startNanos) / 1e9;
    }

    /** Call once every loop. */
    public void update() {
        now = seconds(System.nanoTime());
        heading += wrap(drive.getHeading() - heading);

        // Rate since the newest reading at least RATE_SECONDS old, single loops are too noisy
        double[] old = null;
        for (double[] sample : history) {
            if (now - sample[0] >= RATE_SECONDS) old = sample;
        }
        rate = old == null ? 0 : (heading - old[1]) / (now - old[0]);

        history.addLast(new double[]{now, heading});
        while (now - history.peekFirst()[0] > HISTORY_SECONDS) history.removeFirst();

        if (aprilTag != null) {
            applyCameraSettings();
            readCamera();
        }
        if (fromCamera && now - targetTime > TARGET_TIMEOUT_SECONDS) hasTarget = false;
    }

    /** Sends the camera settings once it is streaming, and again when one changes on the dashboard. */
    private void applyCameraSettings() {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        boolean first = !settingsApplied;
        settingsApplied = true;

        if (first || appliedDecimation != DECIMATION) {
            appliedDecimation = DECIMATION;
            aprilTag.setDecimation((float) Math.max(1, DECIMATION));
        }
        if (first || appliedFocus != FOCUS) {
            appliedFocus = FOCUS;
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            FocusControl.Mode mode = FOCUS < 0 ? FocusControl.Mode.ContinuousAuto : FocusControl.Mode.Fixed;
            if (focus.isModeSupported(mode)) {
                focus.setMode(mode);
                if (FOCUS >= 0) {
                    focus.setFocusLength(Math.max(focus.getMinFocusLength(), Math.min(focus.getMaxFocusLength(), FOCUS)));
                }
            }
        }
        if (first || appliedExposure != EXPOSURE_MS) {
            appliedExposure = EXPOSURE_MS;
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            ExposureControl.Mode mode = EXPOSURE_MS > 0 ? ExposureControl.Mode.Manual : ExposureControl.Mode.AperturePriority;
            if (exposure.isModeSupported(mode)) {
                exposure.setMode(mode);
                if (EXPOSURE_MS > 0) exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
            }
        }
        if (first || appliedGain != GAIN) {
            appliedGain = GAIN;
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (GAIN >= 0) gain.setGain(Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), GAIN)));
        }
    }

    private void readCamera() {
        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) return;

        if (watchingHub) watchHub(detections);

        AprilTagClusterDetection best = null;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (!cluster.metadata.name.contains(TARGET)) continue;
            if (best == null || Math.abs(bearing(cluster)) < Math.abs(bearing(best))) best = cluster;
        }
        if (best == null) return;

        double frameTime = seconds(best.frameAcquisitionNanoTime);
        // Frame from before the gyro history starts, for example right after the gyro was zeroed
        if (history.isEmpty() || frameTime < history.peekFirst()[0]) return;

        bearing = bearing(best);
        distance = distance(best);
        targetName = best.metadata.name;
        // The frame is older than this loop, so use the heading the robot had when it was taken
        targetHeading = headingAt(frameTime) + bearing + AIM_TRIM_DEG;
        targetTime = frameTime;
        hasTarget = true;
        fromCamera = true;
    }

    /** Start waiting for the hub to tip. */
    public void startWatchingHub() {
        hubEnds.clear();
        watchingHub = true;
        hubTipped = false;
        hubName = "none";
        hubMovement = 0;
        hubStillSeconds = 0;
    }

    /** True once a hub tag has been seen holding still, and stays true. Never true without a camera. */
    public boolean hasHubTipped() {
        return hubTipped;
    }

    /** The robot must not move while this is watching, or the tags look like they are moving. */
    private void watchHub(List<AprilTagDetection> detections) {
        double longestStill = -1;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) continue;
            String name = ((AprilTagClusterDetection) detection).metadata.name;
            if (!name.contains(TARGET) || Math.abs(bearing(detection)) > TIP_MAX_BEARING_DEG) continue;

            double time = seconds(detection.frameAcquisitionNanoTime);
            double x = detection.ftcPose.x, y = detection.ftcPose.y, z = detection.ftcPose.z;
            HubEnd end = hubEnds.get(name);
            boolean restart = end == null || time - end.lastSeen > TIP_MAX_GAP_SECONDS;
            if (end == null) {
                end = new HubEnd();
                hubEnds.put(name, end);
            }

            // Measured from where it settled, not from the last frame, so a slow swing still counts as moving
            double movement = restart ? 0 : Math.sqrt(
                    (x - end.x) * (x - end.x) + (y - end.y) * (y - end.y) + (z - end.z) * (z - end.z));
            if (restart || movement > TIP_STILL_INCHES) {
                end.x = x;
                end.y = y;
                end.z = z;
                end.stillSince = time;
            }
            end.lastSeen = time;

            double still = time - end.stillSince;
            if (still >= TIP_HOLD_SECONDS) hubTipped = true;
            if (still > longestStill) {
                longestStill = still;
                hubName = name;
                hubMovement = movement;
                hubStillSeconds = still;
            }
        }
    }

    public String getHubStatus() {
        if (aprilTag == null) return "no camera";
        if (hubTipped) return "TIPPED";
        if (hubName.equals("none")) return "hub not seen";
        return String.format("waiting, %s still %.1f of %.1f s", hubName, hubStillSeconds, TIP_HOLD_SECONDS);
    }

    /** Direction to the target from the robot's center in degrees, positive = left. */
    private static double bearing(AprilTagDetection detection) {
        return Math.toDegrees(Math.atan2(-right(detection), forward(detection)));
    }

    /** Distance along the floor from the robot's center to the target, inches. */
    private static double distance(AprilTagDetection detection) {
        return Math.hypot(right(detection), forward(detection));
    }

    /** How far ahead of the robot's center the target is, level with the floor (undoes the camera tilt). */
    private static double forward(AprilTagDetection detection) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        return detection.ftcPose.y * Math.cos(pitch) - detection.ftcPose.z * Math.sin(pitch) + CAMERA_FORWARD;
    }

    /** How far right of the robot's center the target is. */
    private static double right(AprilTagDetection detection) {
        // The SDK's x comes out mirrored with this camera: on the robot, a tag on the right read as left
        // and auto aim turned away from the hub until it lost the tags
        return -detection.ftcPose.x + CAMERA_RIGHT;
    }

    private double headingAt(double time) {
        double best = heading;
        double bestDiff = Double.MAX_VALUE;
        for (double[] sample : history) {
            double diff = Math.abs(sample[0] - time);
            if (diff < bestDiff) {
                bestDiff = diff;
                best = sample[1];
            }
        }
        return best;
    }

    /** Aim at a heading relative to where the robot faces now, without the camera. Positive = left. */
    public void aimRelative(double degrees) {
        targetHeading = heading + degrees;
        hasTarget = true;
        fromCamera = false;
    }

    /** Forget the target and gyro history. Must be called whenever the gyro is zeroed. */
    public void reset() {
        history.clear();
        hasTarget = false;
        heading = drive.getHeading();
        rate = 0;
    }

    /** Turn power for Drive.drive (positive = right), 0 without a target. */
    public double turnPower() {
        if (!hasTarget) return 0;
        double error = getError();
        double power = KP * error - KD * rate;
        if (Math.abs(error) > TOLERANCE_DEG) power += KS * Math.signum(error);
        return -Math.max(-MAX_TURN, Math.min(MAX_TURN, power));
    }

    /**
     * Forward power for Drive.driveRobotCentric to reach SHOOT_DISTANCE, positive = forward.
     * 0 without a fresh camera distance or while still turning to face the target.
     */
    public double drivePower() {
        if (!hasDistance() || Math.abs(getError()) > DRIVE_AIM_DEG) return 0;
        double error = distance - SHOOT_DISTANCE; // positive = too far away
        if (Math.abs(error) <= DISTANCE_TOLERANCE) return 0;
        double power = DRIVE_KP * error + DRIVE_KS * Math.signum(error);
        return Math.max(-MAX_DRIVE, Math.min(MAX_DRIVE, power));
    }

    private boolean hasDistance() {
        return hasTarget && fromCamera && now - targetTime <= DISTANCE_TIMEOUT_SECONDS;
    }

    /** At the shooting distance, judged from the last camera frame. */
    public boolean isInRange() {
        return hasTarget && fromCamera && Math.abs(distance - SHOOT_DISTANCE) <= DISTANCE_TOLERANCE;
    }

    public boolean hasTarget() {
        return hasTarget;
    }

    /** Degrees left to turn, positive = left. */
    public double getError() {
        return wrap(targetHeading - heading);
    }

    public boolean isAimed() {
        return hasTarget && Math.abs(getError()) <= TOLERANCE_DEG && Math.abs(rate) <= MAX_AIMED_RATE;
    }

    public String getStatus() {
        if (aprilTag == null) return "no camera";
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return "camera starting";
        if (!hasTarget) return "no target";
        String aim = isAimed() ? "AIMED" : String.format("%.1f deg off", getError());
        if (!fromCamera) return aim;
        return aim + String.format(", %.0f in away (want %.0f)", distance, SHOOT_DISTANCE);
    }

    private static double wrap(double degrees) {
        return Math.IEEEremainder(degrees, 360);
    }

    public void addTelemetry(TelemetryPacket packet) {
        packet.put("aimStatus", getStatus());
        packet.put("aimTarget", hasTarget ? targetName : "none");
        packet.put("aimError", hasTarget ? getError() : 0);
        packet.put("aimHeading", heading);
        packet.put("aimTargetHeading", hasTarget ? targetHeading : heading);
        packet.put("aimTurnPower", turnPower());
        packet.put("aimTurnRate", rate);
        packet.put("aimBearing", bearing);
        packet.put("aimDistance", distance);
        packet.put("aimDrivePower", drivePower());
        packet.put("aimed", isAimed());
        packet.put("inRange", isInRange());
        packet.put("hubStatus", getHubStatus());
        packet.put("hubMovement", hubMovement);
        packet.put("hubStillSeconds", hubStillSeconds);
        packet.put("hubTipped", hubTipped);
    }
}
