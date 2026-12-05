package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;

import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous
public class ReverseShootingAuto extends CommandOpMode {
    // Gives up on the hub tipping after this long and drives off without shooting. Leaves time for
    // the 5s of shooting and the driving afterwards within the 30s auto
    private static final long TIP_TIMEOUT_MS = 20000;

    private Drive drive;
    private AutoAim aim;
    private Indexer indexer;
    private Shooter shooter;
    private Intake intake;

    private Command RunAutonomous() {
        return Commands.sequence(
            Commands.waitUntil(this::opModeIsActive),
            // The camera can't see the hub's tags until it tips, wait for one that is holding still
            Commands.runOnce(aim::startWatchingHub),
            Commands.waitUntil(aim::hasHubTipped).withTimeout(TIP_TIMEOUT_MS),
            new ConditionalCommand(
                    shooter.shoot(indexer, intake).withTimeout(5000),
                    new InstantCommand(),
                    aim::hasHubTipped),
            Commands.waitMillis(5000),
            shooter.stop().andThen(intake.autoStop()).andThen(indexer.stop()),
            Commands.waitMillis(50),
            drive.autoDrive(-0.5, 0, 0.0).withTimeout(300),
            Commands.waitMillis(50),
            drive.autoDrive(0, -1, 0.0).withTimeout(1200),
            Commands.waitMillis(50),
            drive.autoDrive(0, 0.5, 0.0).withTimeout(250),
            Commands.waitMillis(50));
    }

    @Override
    public void initialize() {
        drive = new Drive(hardwareMap);
        aim = new AutoAim(hardwareMap, drive, true);
        indexer = new Indexer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);

        schedule(RunAutonomous());

        schedule(new RunCommand(() -> {
            aim.update();

            TelemetryPacket packet = new TelemetryPacket();
            drive.addTelemetry(packet);
            intake.addTelemetry(packet);
            indexer.addTelemetry(packet);
            shooter.addTelemetry(packet);
            aim.addTelemetry(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            telemetry.addData("Hub", aim.getHubStatus());
            telemetry.update();
        }));
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }
}
