package org.firstinspires.ftc.teamcode.subsystems;

import static com.seattlesolvers.solverslib.command.Commands.runOnce;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.buildingblockrobotics.expander.BBRDigitalExpander;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.geometry.Pose2d;

@Config
public class Drive extends SubsystemBase {
    // Heading hold in TeleOp: while the turn stick is centered, the gyro keeps the robot facing the
    // way it was pointing, so the intake dragging can't turn it. Tune live in FTC Dashboard under
    // Configuration > Drive, then copy good values back here.
    public static boolean HOLD_HEADING = true;
    public static double HOLD_KP = 0.015;     // turn power per degree off
    public static double HOLD_KD = 0.0008;    // damping, turn power per degree/second
    public static double HOLD_KS = 0.05;      // extra push once more than HOLD_TOLERANCE_DEG off
    public static double HOLD_TOLERANCE_DEG = 1;
    public static double HOLD_MAX_TURN = 0.5;
    // Most turn power the hold can take from driving at full stick, so 0.15 keeps at least 85% of the
    // drive speed. Driving gently or standing still it can use up to HOLD_MAX_TURN
    public static double HOLD_DRIVING_MAX_TURN = 0.15;
    // Turn stick below this counts as centered
    public static double TURN_DEADBAND = 0.05;
    // After letting go of the turn stick, wait until turning slower than this (or the timeout) before
    // locking the heading, so it doesn't snap back to where the stick was released
    public static double SETTLE_RATE = 40;     // degrees/second
    public static double SETTLE_TIMEOUT = 0.3; // seconds
    // Smoothing of the measured turn rate, 1 = no smoothing
    private static final double RATE_FILTER = 0.4;

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final BBRDigitalExpander exp;

    private final boolean gyroCalibrated;
    // Read once per loop in periodic(), every gyro read is a slow I2C transfer
    private double heading;
    // Degrees/second, positive = turning left (the direction the heading counts up)
    private double rate;
    private long lastHeadingNanos;

    private boolean holding;
    private double holdHeading, holdCorrection;
    private long releasedNanos, lastHoldCallNanos;

    public Drive(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        backLeft.setDirection(DcMotorEx.Direction.REVERSE);
        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);


        exp = hardwareMap.get(BBRDigitalExpander.class, "expander");
        gyroCalibrated = exp.calibrateGyro();
        exp.resetHeading();
        heading = exp.getHeading();

        // Read all motor encoders in one transfer per hub instead of one each
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }

    public void drive(double y, double x, double rx) {
        double botHeading = Math.toRadians(getHeading());

        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        driveRobotCentric(rotY, rotX, rx);
    }

    /**
     * Field centric TeleOp drive that holds the heading while the turn stick is centered. Turning
     * with the stick works as normal, the new heading is held once the stick is let go.
     */
    public void driveHoldingHeading(double y, double x, double rx) {
        long now = System.nanoTime();
        // First call, or something else (auto aim) drove in between: hold the heading it left us at
        if ((now - lastHoldCallNanos) / 1e9 > 0.1) releaseHeading();
        lastHoldCallNanos = now;

        if (!HOLD_HEADING || Math.abs(rx) > TURN_DEADBAND) {
            releaseHeading();
            drive(y, x, rx);
            return;
        }
        if (!holding) {
            boolean settling = Math.abs(rate) > SETTLE_RATE && (now - releasedNanos) / 1e9 < SETTLE_TIMEOUT;
            if (settling) {
                drive(y, x, 0);
                return;
            }
            holdHeading = heading;
            holding = true;
        }

        double error = wrap(holdHeading - heading); // positive = needs to turn left
        double power = HOLD_KP * error - HOLD_KD * rate;
        if (Math.abs(error) > HOLD_TOLERANCE_DEG) power += HOLD_KS * Math.signum(error);

        double botHeading = Math.toRadians(heading);
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        // The hold only gets the power driving isn't using, or HOLD_DRIVING_MAX_TURN if that's more
        double spare = 1 - (Math.abs(rotY) + Math.abs(rotX * 1.1));
        double maxTurn = Math.min(HOLD_MAX_TURN, Math.max(HOLD_DRIVING_MAX_TURN, spare));
        // Turn power is positive = right
        holdCorrection = -Math.max(-maxTurn, Math.min(maxTurn, power));
        driveKeepingTurn(rotY, rotX, holdCorrection);
    }

    /** Stop holding, the next centered stick holds whatever heading the robot settles at. */
    public void releaseHeading() {
        holding = false;
        holdCorrection = 0;
        releasedNanos = System.nanoTime();
    }

    /**
     * Like driveRobotCentric, but the turn always gets the power it asks for. Driving isn't slowed
     * unless a wheel would go over full power, and then only as much as needed to fit the turn in.
     */
    private void driveKeepingTurn(double rotY, double rotX, double rx) {
        rotX = rotX * 1.1;
        // Same scaling as driveRobotCentric for the driving part, so the sticks feel the same
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX), 1);
        double[] move = {(rotY + rotX) / denominator, (rotY - rotX) / denominator,
                (rotY - rotX) / denominator, (rotY + rotX) / denominator};
        double[] turn = {rx, rx, -rx, -rx};

        // Largest scale for the driving part that keeps every wheel within full power
        double scale = 1;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(move[i]) < 1e-6) continue;
            double room = 1 - turn[i] * Math.signum(move[i]);
            scale = Math.min(scale, Math.max(0, room / Math.abs(move[i])));
        }
        setPowers(move[0] * scale + turn[0], move[1] * scale + turn[1],
                move[2] * scale + turn[2], move[3] * scale + turn[3]);
    }

    private static double wrap(double degrees) {
        return Math.IEEEremainder(degrees, 360);
    }

    /** Forward, strafe (positive = right) and turn (positive = right), relative to the robot. */
    public void driveRobotCentric(double rotY, double rotX, double rx) {
        rotX = rotX * 1.1;

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        setPowers((rotY + rotX + rx) / denominator, (rotY - rotX + rx) / denominator,
                (rotY - rotX - rx) / denominator, (rotY + rotX - rx) / denominator);
    }

    // Remembered for telemetry, asking the hub for them costs a transfer each
    private double flPower, blPower, frPower, brPower;

    private void setPowers(double fl, double bl, double fr, double br) {
        frontLeft.setPower(flPower = fl);
        backLeft.setPower(blPower = bl);
        frontRight.setPower(frPower = fr);
        backRight.setPower(brPower = br);
    }

    public Command autoDrive(double y, double x, double rx) {
        return runEnd(() -> drive(y, x, rx), this::stop);
    }

    public void stop() {
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setPowers(0, 0, 0, 0);
    }

    public void resetYaw() {
        exp.resetHeading();
        heading = 0;
        lastHeadingNanos = 0; // the jump to 0 isn't a real turn
        releaseHeading();
    }

    @Override
    public void periodic() {
        double newHeading = exp.getHeading();
        long now = System.nanoTime();
        double dt = (now - lastHeadingNanos) / 1e9;
        if (lastHeadingNanos != 0 && dt > 0 && dt < 0.5) {
            rate += RATE_FILTER * (wrap(newHeading - heading) / dt - rate);
        }
        lastHeadingNanos = now;
        heading = newHeading;
    }

    /** Heading in degrees from the last periodic(). OpModes without the CommandScheduler must call periodic() each loop. */
    public double getHeading() {
        return heading;
    }

    public BBRDigitalExpander.Pose2D getPos() {
        return exp.getPose();
    }

    public void addTelemetry(TelemetryPacket packet) {
        packet.put("heading", getHeading());
        packet.put("gyroCalibrated", gyroCalibrated);
        packet.put("turnRate", rate);
        packet.put("holdingHeading", holding);
        packet.put("holdHeading", holding ? holdHeading : heading);
        packet.put("holdError", holding ? wrap(holdHeading - heading) : 0);
        packet.put("holdCorrection", holdCorrection);

        packet.put("flPos", frontLeft.getCurrentPosition());
        packet.put("frPos", frontRight.getCurrentPosition());
        packet.put("blPos", backLeft.getCurrentPosition());
        packet.put("brPos", backRight.getCurrentPosition());

        packet.put("flPower", flPower);
        packet.put("frPower", frPower);
        packet.put("blPower", blPower);
        packet.put("brPower", brPower);
    }
}
