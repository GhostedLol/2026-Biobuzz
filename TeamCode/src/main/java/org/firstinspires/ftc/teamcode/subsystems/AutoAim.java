package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayDeque;
import java.util.List;

/**
 * Turns the robot to face the hub. The webcam only decides which gyro heading to face, and the
 * gyro does the actual turning, so slow or dropped camera frames don't make the robot wobble.
 * Works without a webcam plugged in, it just never finds a target.
 */
@Config
public class AutoAim {
    // Everything here shows up in FTC Dashboard under Configuration > AutoAim and changes live, except
    // the lens calibration, which needs the OpMode restarted. Copy good values back into this file.

    // Turning, tune with the "Aim Turn Tuner" OpMode (no camera needed)
    public static double KP = 0.012;
    public static double KD = 0.0005;
    public static double KS = 0.10;     // power that just barely gets the robot turning
    public static double MAX_TURN = 0.6;
    public static double TOLERANCE_DEG = 1.5;
    public static double MAX_AIMED_RATE = 10; // degrees/second

    // Camera mount, measured from the robot's center (inches, degrees)
    public static double CAMERA_FORWARD = 0;
    public static double CAMERA_RIGHT = 0;
    public static double CAMERA_PITCH_DEG = 0; // positive = tilted up
    // Final correction if shots miss to one side, positive = aim further left
    public static double AIM_TRIM_DEG = 0;

    // "RED SCORING", "RED AUDIENCE", "BLUE SCORING" or "BLUE AUDIENCE", part of a name works too.
    // Empty = whichever cluster is closest to straight ahead
    public static String TARGET = "";
    public static double TARGET_TIMEOUT_SECONDS = 1.5;
    // Lens calibration at 640x480, leave FX and FY at 0 to use the SDK's built-in calibration
    public static double FX = 0, FY = 0, CX = 320, CY = 240;

    private static final double HISTORY_SECONDS = 1;
    private static final double RATE_SECONDS = 0.05;

    private final Drive drive;
    private AprilTagProcessor aprilTag;

    // Recent gyro readings as {seconds, unwrapped heading}, to look up the heading when a frame was taken
    private final ArrayDeque<double[]> history = new ArrayDeque<>();
    private final long startNanos = System.nanoTime();
    private double heading, rate;

    private boolean hasTarget, fromCamera;
    private double targetHeading, targetTime, range, bearing;
    private String targetName = "none";

    public AutoAim(HardwareMap hardwareMap, Drive drive, boolean useCamera) {
        this.drive = drive;
        heading = drive.getHeading();
        if (!useCamera) return;

        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null || !webcam.isAttached()) return;

        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder();
        if (FX > 0 && FY > 0) builder.setLensIntrinsics(FX, FY, CX, CY);
        aprilTag = builder.build();
        aprilTag.setDecimation(2);
        new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .build();
    }

    private double seconds(long nanos) {
        return (nanos - startNanos) / 1e9;
    }

    /** Call once every loop. */
    public void update() {
        double now = seconds(System.nanoTime());
        heading += wrap(drive.getHeading() - heading);

        // Rate since the newest reading at least RATE_SECONDS old, single loops are too noisy
        double[] old = null;
        for (double[] sample : history) {
            if (now - sample[0] >= RATE_SECONDS) old = sample;
        }
        rate = old == null ? 0 : (heading - old[1]) / (now - old[0]);

        history.addLast(new double[]{now, heading});
        while (now - history.peekFirst()[0] > HISTORY_SECONDS) history.removeFirst();

        if (aprilTag != null) readCamera();
        if (fromCamera && now - targetTime > TARGET_TIMEOUT_SECONDS) hasTarget = false;
    }

    private void readCamera() {
        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) return;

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
        range = best.ftcPose.range;
        targetName = best.metadata.name;
        // The frame is older than this loop, so use the heading the robot had when it was taken
        targetHeading = headingAt(frameTime) + bearing + AIM_TRIM_DEG;
        targetTime = frameTime;
        hasTarget = true;
        fromCamera = true;
    }

    /** Direction to the target from the robot's center in degrees, positive = left. */
    private static double bearing(AprilTagDetection detection) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = detection.ftcPose.y * Math.cos(pitch) - detection.ftcPose.z * Math.sin(pitch);
        return Math.toDegrees(Math.atan2(-(detection.ftcPose.x + CAMERA_RIGHT), forward + CAMERA_FORWARD));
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

    private static double wrap(double degrees) {
        return Math.IEEEremainder(degrees, 360);
    }

    public void addTelemetry(TelemetryPacket packet) {
        packet.put("aimCamera", aprilTag != null);
        packet.put("aimTarget", hasTarget ? targetName : "none");
        packet.put("aimError", hasTarget ? getError() : 0);
        packet.put("aimHeading", heading);
        packet.put("aimTargetHeading", hasTarget ? targetHeading : heading);
        packet.put("aimTurnPower", turnPower());
        packet.put("aimTurnRate", rate);
        packet.put("aimBearing", bearing);
        packet.put("aimRange", range);
        packet.put("aimed", isAimed());
    }
}
