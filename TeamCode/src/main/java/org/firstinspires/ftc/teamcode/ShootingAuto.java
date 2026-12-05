package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous
public class ShootingAuto extends CommandOpMode {
    private Drive drive;
    private Indexer indexer;
    private Shooter shooter;
    private Intake intake;

    private Command RunAutonomous() {
        return Commands.sequence(
            Commands.waitUntil(this::opModeIsActive),
            shooter.shoot(indexer, intake).withTimeout(5000),
            shooter.stop().andThen(intake.autoStop()).andThen(indexer.stop()),
            Commands.waitMillis(500),
            drive.autoDrive(-0.5, 0, 0.0).withTimeout(150),
            Commands.waitMillis(500),
            drive.autoDrive(0, 1, 0.0).withTimeout(1500),
            Commands.waitMillis(500),
            drive.autoDrive(0, -0.5, 0.0).withTimeout(250),
            Commands.waitMillis(500),
            drive.autoDrive(-1, 0, 0.0).withTimeout(1900),
            Commands.waitMillis(500),
            drive.autoDrive(0, -0.5, 0.0).withTimeout(100));
    }

    @Override
    public void initialize() {
        drive = new Drive(hardwareMap);
        indexer = new Indexer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);

        schedule(RunAutonomous());

        schedule(new RunCommand(() -> {
            TelemetryPacket packet = new TelemetryPacket();
            drive.addTelemetry(packet);
            intake.addTelemetry(packet);
            indexer.addTelemetry(packet);
            shooter.addTelemetry(packet);
        }));
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }
}
