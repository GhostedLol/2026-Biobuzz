package org.firstinspires.ftc.teamcode.pedroauto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.Supplier;

/**
 * Auto using Pedro Pathing, with position from wheel encoders + gyro + camera.
 * 1. Start (50, 9): measure the hub tags, turn on the spot to aim, shoot 5 s
 * 2. Turn left, drive to (8, 8) intaking
 * 3. Back up to (14, 8)
 * 4. Curve, bowing away from the hub, to (58, 135), aim, shoot 5 s
 * 5. Drive to (8, 115)
 * 6. Drive to (9, 115)
 * Place the robot at the start with the shooter facing the hub (intake toward the audience wall)
 * and keep it still during init.
 */
@Autonomous(name = "Pedro Camera Auto", group = "Pedro")
public class PedroCameraAuto extends CommandOpMode {
    private Follower follower;
    private CameraFusedLocalizer localizer;
    private HubCamera camera;
    private Indexer indexer;
    private Intake intake;
    private Shooter shooter;
    private String step = "init";

    @Override
    public void initialize() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        camera = new HubCamera(hardwareMap);
        // Calibrates the gyro, the robot must be still
        localizer = new CameraFusedLocalizer(Constants.localizer(hardwareMap), camera);
        follower = new Follower(localizer, Constants.drivetrain(hardwareMap),
                new Foresight(Constants.foresightConfig));
        indexer = new Indexer(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        schedule(new RunCommand(this::updateRobot));
        schedule(Commands.sequence(
                Commands.waitUntil(this::opModeIsActive),
                routine(),
                Commands.runOnce(() -> {
                    step = "done";
                    follower.stop();
                })));

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Camera", camera.status());
        telemetry.update();
    }

    private Command routine() {
        return Commands.sequence(
                // 1. Start
                Commands.runOnce(() -> {
                    step = "measuring tags";
                    follower.setPose(pose(AutoConfig.START_X, AutoConfig.START_Y, AutoConfig.START_HEADING));
                    localizer.startLearning();
                }),
                Commands.waitMillis(AutoConfig.LEARN_MS),
                Commands.runOnce(localizer::finishLearning),
                aim("1 aim"),
                shoot("1 shoot"),

                // 2. Face left, then drive in with the intake running
                turnTo("2 turn", AutoConfig.INTAKE_HEADING),
                Commands.deadline(
                        Commands.sequence(
                                drive("2 intake", 3000, () -> straight(
                                        AutoConfig.INTAKE_X, AutoConfig.INTAKE_Y, AutoConfig.INTAKE_HEADING)),
                                Commands.waitMillis(500)),
                        intake.run(1)),

                // 3. Back up
                drive("3 back up", 1500, () -> straight(
                        AutoConfig.BACKUP_X, AutoConfig.BACKUP_Y, AutoConfig.INTAKE_HEADING)),

                // 4. Curve to the far shooting spot
                drive("4 curve", 6000, this::curveToShot),
                aim("4 aim"),
                shoot("4 shoot"),

                // 5
                AutoConfig.INTAKE_AT_FIVE
                        ? Commands.deadline(driveToFive(), intake.run(1))
                        : driveToFive(),

                // 6
                drive("6", 1000, () -> straight(AutoConfig.SIX_X, AutoConfig.SIX_Y, AutoConfig.END_HEADING)));
    }

    private Command driveToFive() {
        return drive("5", 4000, () -> straight(AutoConfig.FIVE_X, AutoConfig.FIVE_Y, AutoConfig.END_HEADING));
    }

    /** Runs every loop: position, path following and telemetry. */
    private void updateRobot() {
        follower.update();

        Pose pose = follower.pose();
        telemetry.addData("Step", step);
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Camera correction", "x %.1f  y %.1f", localizer.correctionX(), localizer.correctionY());
        telemetry.addData("Camera", localizer.cameraSummary());
        telemetry.update();

        TelemetryPacket packet = new TelemetryPacket();
        packet.put("autoStep", step);
        packet.put("autoX", pose.x());
        packet.put("autoY", pose.y());
        packet.put("autoHeading", Math.toDegrees(pose.heading()));
        packet.put("autoCorrectionX", localizer.correctionX());
        packet.put("autoCorrectionY", localizer.correctionY());
        shooter.addTelemetry(packet);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private static Pose pose(double x, double y, double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }

    /** Straight line from wherever the robot is now, turning to the end heading on the way. */
    private Path straight(double x, double y, double degrees) {
        Pose from = follower.pose();
        Pose to = pose(x, y, degrees);
        return line(from, to).linear(from.heading(), to.heading());
    }

    private Path curveToShot() {
        Pose from = follower.pose();
        double endHeading = shootHeading(AutoConfig.SHOOT_X, AutoConfig.SHOOT_Y);
        Pose to = new Pose(AutoConfig.SHOOT_X, AutoConfig.SHOOT_Y, endHeading);
        double dx = to.x() - from.x(), dy = to.y() - from.y();
        double length = Math.max(Math.hypot(dx, dy), 1e-6);
        // A quadratic curve only reaches half way to its middle point, hence the 2.
        // (dy, -dx) points to the right of the direction of travel
        Pose control = new Pose(
                (from.x() + to.x()) / 2 + 2 * AutoConfig.CURVE_RIGHT * dy / length,
                (from.y() + to.y()) / 2 - 2 * AutoConfig.CURVE_RIGHT * dx / length);
        return curve(from, control, to).linear(from.heading(), endHeading);
    }

    /** Follow a path until it arrives or its time runs out, then hold the end. */
    private Command drive(String name, long timeoutMs, Supplier<Path> path) {
        Pose[] end = new Pose[1];
        return new FunctionalCommand(
                () -> {
                    step = name;
                    Path p = path.get();
                    end[0] = p.endPose();
                    follower.follow(p);
                },
                () -> {
                },
                interrupted -> follower.hold(end[0]),
                () -> !follower.following() || arrived(end[0])
        ).withTimeout(timeoutMs);
    }

    private boolean arrived(Pose target) {
        Pose pose = follower.pose();
        return pose.distance(target) <= AutoConfig.ARRIVE_INCHES
                && Math.abs(headingError(target.heading())) <= Math.toRadians(AutoConfig.ARRIVE_DEG)
                && Math.hypot(follower.velocity().vx, follower.velocity().vy) <= AutoConfig.ARRIVE_SPEED;
    }

    private double headingError(double target) {
        return Math.IEEEremainder(target - follower.pose().heading(), 2 * Math.PI);
    }

    private Command turnTo(String name, double degrees) {
        double target = Math.toRadians(degrees);
        return new FunctionalCommand(
                () -> {
                    step = name;
                    follower.hold(follower.pose().withHeading(target));
                },
                () -> {
                },
                interrupted -> {
                },
                () -> Math.abs(headingError(target)) <= Math.toRadians(AutoConfig.ARRIVE_DEG)
        ).withTimeout(1500);
    }

    /** Direction from a spot to the hub, radians. */
    private static double hubDirection(double x, double y) {
        return Math.atan2(AutoConfig.HUB_Y - y, AutoConfig.HUB_X - x);
    }

    /** Robot (intake) heading that points the shooter on the back at the hub, radians. */
    private static double shootHeading(double x, double y) {
        return hubDirection(x, y) + Math.PI;
    }

    /**
     * Turn on the spot to point the shooter at the hub. Aims at the hub position from AutoConfig
     * until the camera sees a tag cluster in roughly that direction, then aims at the cluster.
     */
    private Command aim(String name) {
        Pose[] spot = new Pose[1];
        double[] target = new double[1];
        boolean[] seen = new boolean[1];
        return new FunctionalCommand(
                () -> {
                    step = name;
                    spot[0] = follower.pose();
                    target[0] = shootHeading(spot[0].x(), spot[0].y());
                    seen[0] = false;
                    follower.hold(spot[0].withHeading(target[0]));
                },
                () -> {
                    double expected = hubDirection(spot[0].x(), spot[0].y());
                    double best = Math.toRadians(AutoConfig.AIM_WINDOW_DEG);
                    Double found = null;
                    for (HubCamera.Sighting s : localizer.latestSightings()) {
                        if (!s.name.contains(AutoConfig.TARGET)) continue;
                        // The frame is older than this loop, use the heading it was taken at
                        Double heading = localizer.headingAt(s.frameNanos);
                        if (heading == null) continue;
                        double toTag = heading + Math.toRadians(s.bearing() + AutoAim.AIM_TRIM_DEG);
                        double off = Math.abs(Math.IEEEremainder(toTag - expected, 2 * Math.PI));
                        if (off < best) {
                            best = off;
                            found = toTag;
                        }
                    }
                    if (found != null) {
                        target[0] = found + Math.PI; // the shooter is on the back
                        seen[0] = true;
                        follower.hold(spot[0].withHeading(target[0]));
                    }
                },
                interrupted -> {
                },
                () -> seen[0]
                        && Math.abs(headingError(target[0])) <= Math.toRadians(AutoConfig.AIM_TOLERANCE_DEG)
                        && Math.abs(follower.velocity().omega) <= Math.toRadians(10)
        ).withTimeout(AutoConfig.AIM_TIMEOUT_MS);
    }

    /** Spin up, then intake and index once at speed, holding the aim. */
    private Command shoot(String name) {
        return Commands.sequence(
                Commands.runOnce(() -> step = name),
                shooter.shoot(indexer, intake).withTimeout(AutoConfig.SHOOT_MS));
    }

    @Override
    public void end() {
        if (follower != null) follower.stop();
        if (camera != null) camera.close();
    }
}
