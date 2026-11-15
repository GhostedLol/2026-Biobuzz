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
public class ParkFromCentre extends CommandOpMode {
    private Drive drive;
    private Indexer indexer;
    private Shooter shooter;
    private Intake intake;

    private Command RunAutonomous() {
        return Commands.sequence(
                drive.autoDrive(0.5, -1, 0.0).withTimeout(200));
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
