package org.firstinspires.ftc.teamcode.pedroauto;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

import java.util.ArrayDeque;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Pedro localizer: wheel encoders + gyro, with x/y nudged toward what the camera sees.
 * Heading always comes from the gyro.
 *
 * Each hub tag cluster is a landmark. Its field position is measured from the known start pose
 * (or taken from AutoConfig). Seeing it again later says where the robot really is, and a share of
 * the difference from the encoder position is added as a correction.
 */
class CameraFusedLocalizer implements Localizer {
    private static final long HISTORY_NANOS = 1_000_000_000L;
    private static final long MAX_TIME_GAP_NANOS = 100_000_000L;

    private static class Sample {
        long nanos;
        Pose odometry;
        double turnRate; // degrees/second
    }

    private final Localizer odometry;
    private final HubCamera camera;

    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    // Name -> {x, y, height}
    private final Map<String, double[]> learned = new HashMap<>();
    // Name -> {sum x, sum y, sum height, frames}
    private final Map<String, double[]> learning = new HashMap<>();
    private boolean isLearning;

    private double correctionX, correctionY;
    private List<HubCamera.Sighting> latest = Collections.emptyList();
    private String lastResult = "no tags yet";
    private int accepted, rejected;

    CameraFusedLocalizer(Localizer odometry, HubCamera camera) {
        this.odometry = odometry;
        this.camera = camera;
    }

    @Override
    public void update() {
        odometry.update();

        Sample sample = new Sample();
        sample.nanos = System.nanoTime();
        sample.odometry = odometry.state().pose();
        Sample previous = history.peekLast();
        if (previous != null) {
            double dt = (sample.nanos - previous.nanos) / 1e9;
            double turned = Math.IEEEremainder(sample.odometry.heading() - previous.odometry.heading(), 2 * Math.PI);
            // Smoothed, a single loop is too noisy
            if (dt > 0) sample.turnRate = previous.turnRate + 0.3 * (Math.toDegrees(turned) / dt - previous.turnRate);
        }
        history.addLast(sample);
        while (sample.nanos - history.peekFirst().nanos > HISTORY_NANOS) history.removeFirst();

        latest = camera.read();
        for (HubCamera.Sighting sighting : latest) use(sighting);
    }

    private void use(HubCamera.Sighting sighting) {
        // Where the robot was when the frame was taken, frames arrive late
        Sample then = sampleAt(sighting.frameNanos);
        if (then == null || sighting.range() > AutoConfig.MAX_RANGE) return;

        double heading = then.odometry.heading();
        double x = then.odometry.x() + correctionX;
        double y = then.odometry.y() + correctionY;
        // Robot -> tag, in field directions
        double toTagX = sighting.forward * Math.cos(heading) - sighting.left * Math.sin(heading);
        double toTagY = sighting.forward * Math.sin(heading) + sighting.left * Math.cos(heading);

        if (isLearning) {
            double[] sum = learning.get(sighting.name);
            if (sum == null) learning.put(sighting.name, sum = new double[4]);
            sum[0] += x + toTagX;
            sum[1] += y + toTagY;
            sum[2] += sighting.height;
            sum[3]++;
            return;
        }
        if (!AutoConfig.CAMERA_POSE || Math.abs(then.turnRate) > AutoConfig.MAX_TURN_RATE) return;

        double[] landmark = landmark(sighting.name);
        if (landmark == null) {
            lastResult = sighting.name + ": position unknown";
            return;
        }
        if (Math.abs(sighting.height - landmark[2]) > AutoConfig.HEIGHT_TOLERANCE) {
            rejected++;
            lastResult = sighting.name + ": ignored, hub tipped";
            return;
        }
        double errorX = landmark[0] - toTagX - x;
        double errorY = landmark[1] - toTagY - y;
        double error = Math.hypot(errorX, errorY);
        if (error > AutoConfig.MAX_ERROR) {
            rejected++;
            lastResult = String.format("%s: ignored, %.0f in off", sighting.name, error);
            return;
        }
        // Far tags are less accurate, trust them less
        double gain = AutoConfig.CAMERA_GAIN * Math.min(1, 40 / sighting.range());
        double step = Math.min(gain * error, AutoConfig.MAX_STEP);
        if (error > 1e-6) {
            correctionX += errorX / error * step;
            correctionY += errorY / error * step;
        }
        accepted++;
        lastResult = String.format("%s: %.1f in off, correcting", sighting.name, error);
    }

    private Sample sampleAt(long nanos) {
        Sample closest = null;
        long gap = MAX_TIME_GAP_NANOS;
        for (Sample s : history) {
            long diff = Math.abs(s.nanos - nanos);
            if (diff <= gap) {
                gap = diff;
                closest = s;
            }
        }
        return closest;
    }

    /** Odometry heading (radians) when a frame was taken, null if that was too long ago. */
    Double headingAt(long nanos) {
        Sample sample = sampleAt(nanos);
        return sample == null ? null : sample.odometry.heading();
    }

    /** A position measured this run wins over the one written in AutoConfig. */
    private double[] landmark(String name) {
        double[] measured = learned.get(name);
        return measured != null ? measured : AutoConfig.knownLandmark(name);
    }

    /** Start measuring tag positions. The robot must be still at a correctly set pose. */
    void startLearning() {
        learning.clear();
        isLearning = true;
    }

    void finishLearning() {
        isLearning = false;
        for (Map.Entry<String, double[]> entry : learning.entrySet()) {
            double[] sum = entry.getValue();
            if (sum[3] < AutoConfig.LEARN_MIN_FRAMES) continue;
            learned.put(entry.getKey(), new double[]{sum[0] / sum[3], sum[1] / sum[3], sum[2] / sum[3]});
        }
    }

    /** Clusters in the frame read by the last update(), usually empty between frames. */
    List<HubCamera.Sighting> latestSightings() {
        return latest;
    }

    String cameraSummary() {
        return String.format("%s | measured %s | used %d, ignored %d | %s",
                camera.status(), learned.keySet(), accepted, rejected, lastResult);
    }

    double correctionX() {
        return correctionX;
    }

    double correctionY() {
        return correctionY;
    }

    @Override
    public MotionState state() {
        MotionState state = odometry.state();
        Pose pose = state.pose();
        return state.withPose(new Pose(pose.x() + correctionX, pose.y() + correctionY, pose.heading()));
    }

    @Override
    public void setPose(Pose pose) {
        odometry.setPose(pose);
        correctionX = 0;
        correctionY = 0;
        history.clear();
    }

    @Override
    public void reset() {
        odometry.reset();
        correctionX = 0;
        correctionY = 0;
        history.clear();
        learned.clear();
    }
}
