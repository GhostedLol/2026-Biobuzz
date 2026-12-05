package org.firstinspires.ftc.teamcode.subsystems;

import static com.seattlesolvers.solverslib.command.Commands.runOnce;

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

public class Drive extends SubsystemBase {
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final BBRDigitalExpander exp;

    private final boolean gyroCalibrated;
    // Read once per loop in periodic(), every gyro read is a slow I2C transfer
    private double heading;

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
    }

    @Override
    public void periodic() {
        heading = exp.getHeading();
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
