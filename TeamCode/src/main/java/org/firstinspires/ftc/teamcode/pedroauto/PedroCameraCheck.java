package org.firstinspires.ftc.teamcode.pedroauto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.HashMap;
import java.util.Map;

/**
 * Checks the camera position without driving the motors.
 * 1. Left/right: looking the way the camera looks, with a hub tag to the right, "camera right" must
 *    be positive. If not, flip AutoConfig.MIRROR_X.
 * 2. Measuring tags: put the robot exactly at CHECK_X/Y/HEADING (dashboard), press A, and copy the
 *    {x, y, height} shown into AutoConfig.
 * 3. After A, push the robot around: the pose should stay true while it can see a measured tag.
 */
@TeleOp(name = "Pedro Camera Check", group = "Diagnostics")
public class PedroCameraCheck extends LinearOpMode {
    @Override
    public void runOpMode() {
        HubCamera camera = new HubCamera(hardwareMap);
        CameraFusedLocalizer localizer = new CameraFusedLocalizer(Constants.localizer(hardwareMap), camera);
        Map<String, HubCamera.Sighting> lastSeen = new HashMap<>();
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();

        long learnUntil = 0;
        boolean wasA = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !wasA) {
                localizer.setPose(new Pose(AutoConfig.CHECK_X, AutoConfig.CHECK_Y,
                        Math.toRadians(AutoConfig.CHECK_HEADING)));
                localizer.startLearning();
                learnUntil = System.currentTimeMillis() + AutoConfig.LEARN_MS;
            }
            wasA = gamepad1.a;
            localizer.update();
            if (learnUntil != 0 && System.currentTimeMillis() > learnUntil) {
                localizer.finishLearning();
                learnUntil = 0;
            }
            for (HubCamera.Sighting s : localizer.latestSightings()) lastSeen.put(s.name, s);

            Pose pose = localizer.state().pose();
            double heading = pose.heading();
            telemetry.addLine("A = robot is at the CHECK pose, measure tags. Keep still for a second.");
            telemetry.addData("Camera", localizer.cameraSummary());
            telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(heading));
            for (HubCamera.Sighting s : lastSeen.values()) {
                boolean fresh = System.nanoTime() - s.frameNanos < 500_000_000L;
                telemetry.addData(s.name + (fresh ? "" : " (old)"), "distance %.1f  camera right %.1f", s.range(), s.cameraRight());
                if (fresh) {
                    telemetry.addData("  {x, y, height}", "{%.1f, %.1f, %.1f}",
                            pose.x() + s.forward * Math.cos(heading) - s.left * Math.sin(heading),
                            pose.y() + s.forward * Math.sin(heading) + s.left * Math.cos(heading),
                            s.height);
                }
            }
            telemetry.update();
        }
        camera.close();
    }
}
