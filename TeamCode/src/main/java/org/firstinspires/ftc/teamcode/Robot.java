package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.function.BooleanSupplier;


public class Robot {
    private final Drive drive;
    private final AutoAim aim;
    private final Intake intake;
    private final Indexer indexer;
    private final Shooter shooter;
    private final Flower flower;
    private final Command autoAim;

    private final GamepadEx driver;
    private final Telemetry telemetry;
    private final FtcDashboard dashboard;
    ElapsedTime looptimer = new ElapsedTime();

    public Robot(HardwareMap hardwareMap, Gamepad gamepad, Telemetry telemetry) {
        this.telemetry = telemetry;
        dashboard = FtcDashboard.getInstance();

        drive = new Drive(hardwareMap);
        aim = new AutoAim(hardwareMap, drive, true);

        intake = new Intake(hardwareMap);
        indexer = new Indexer(hardwareMap);
        shooter = new Shooter(hardwareMap);

        flower = new Flower(hardwareMap);

        driver = new GamepadEx(gamepad);

        CommandScheduler.getInstance().schedule(new RunCommand(this::robotPeriodic));


        //      Drive vroom vroom
        drive.setDefaultCommand(
                drive.run(() -> drive.driveHoldingHeading(
                        -gamepad.left_stick_y, gamepad.left_stick_x, gamepad.right_stick_x)));
        driver.getGamepadButton(GamepadKeys.Button.OPTIONS)
                .whenPressed(() -> {
                    drive.resetYaw();
                    aim.reset();
                });


        //      Intake oooooo
        new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.5)
                .whenActive(intake.run(1))
                .whenInactive(intake.stop());

        driver.getGamepadButton(GamepadKeys.Button.B)
                .whenActive(intake.run(-1))
                .whenInactive(intake.stop());

        intake.setDefaultCommand(intake.stop());

        //      FLAWAH
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(flower.activePosition())
                .whenInactive(flower.resetPosition());

        driver.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(flower.resetPosition());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(flower.adjustActivePosition(0.05));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(flower.adjustActivePosition(-0.05));



        //      Shooter ︻デ═一
        Trigger shootTrigger = new Trigger(() -> driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.5)
                .whenActive(shooter.run())
                .whenActive(intake.run(1))
                .whenInactive(intake.stop())
                .whenInactive(shooter.stop());

        driver.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                        .whenPressed(shooter.adjustRPS(-0.5));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(shooter.adjustRPS(0.5));


        //      Indexer! Only runs while both A and the right trigger are held
        driver.getGamepadButton(GamepadKeys.Button.A).and(shootTrigger)
                .whileActiveOnce(indexer.reverse(0.5).interruptOn(shooter::atRPS).andThen(indexer.feed(1)));

        driver.getGamepadButton(GamepadKeys.Button.Y)
                .whenActive(indexer.feed(1))
                .whenInactive(indexer.stop());


        //      Auto aim and shoot! While the left bumper is held: turns to face the hub, drives to the
        // shooting distance and spins up the shooter. Feeds like A + right trigger once it's aimed,
        // at the distance and up to speed
        autoAim = drive.run(() -> drive.driveRobotCentric(aim.drivePower(), 0, aim.turnPower()));
        Trigger autoShoot = driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whileActiveOnce(autoAim)
                .whenActive(shooter.run())
                .whenActive(intake.run(1))
                .whenInactive(intake.stop())
                .whenInactive(shooter.stop());
        BooleanSupplier readyToShoot = () -> shooter.atRPS() && aim.isAimed() && aim.isInRange();
        autoShoot.whileActiveOnce(indexer.reverse(0.5).interruptOn(readyToShoot).andThen(indexer.feed(1)));

        indexer.setDefaultCommand(indexer.reverse(0.5));



        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    public void robotPeriodic() {
        aim.update();

        TelemetryPacket packet = new TelemetryPacket();
        drive.addTelemetry(packet);
        aim.addTelemetry(packet);
        intake.addTelemetry(packet);
        indexer.addTelemetry(packet);
        shooter.addTelemetry(packet);
        flower.addTelemetry(packet);

        double loop_time = looptimer.milliseconds();
        looptimer.reset();
        packet.put("Loop Time", loop_time);

        dashboard.sendTelemetryPacket(packet);
        telemetry.addData("Status", "Running");
        telemetry.addData("Auto aim", (autoAim.isScheduled() ? "ON, " : "off, ") + aim.getStatus());
        telemetry.addData("Aim power", "turn %.2f  drive %.2f", aim.turnPower(), aim.drivePower());
        telemetry.addData("Heading", "%.1f", drive.getHeading());
        telemetry.addData("Loop time", "%.0f ms", loop_time);
        telemetry.update();
    }
}

//Controller docs
//Spin shoot: hold the right trigger.
//Index: hold A (only works when shooter has spun up).
//Intake: hold the left trigger.
//Outtake: hold B.
//Reset yaw: press options
//Heading hold: with the right stick centered the robot keeps facing the same way, so the intake can't drag it around
//Auto aim and shoot: hold the left bumper, it faces the hub, drives to the shooting distance, spins up and feeds once ready
//Force index: hold X