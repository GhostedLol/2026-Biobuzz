package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.subsystems.AutoAim;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

/**
 * Tunes the AutoAim turning gains using only the gyro, no camera needed.
 * Changed gains are lost when the app restarts, copy them into AutoAim.java.
 */
@TeleOp(name = "Aim Turn Tuner", group = "Diagnostics")
public class TestAimTurn extends LinearOpMode {
    private static final String[] NAMES = {"KP", "KD", "KS"};
    private static final double[] STEPS = {0.001, 0.0002, 0.01};

    @Override
    public void runOpMode() {
        CommandScheduler.getInstance().reset();
        Drive drive = new Drive(hardwareMap);
        AutoAim aim = new AutoAim(hardwareMap, drive, false);
        ElapsedTime timer = new ElapsedTime();
        boolean aimedBefore = false;
        int selected = 0;
        double startError = 0, overshoot = 0, settleTime = 0;

        telemetry.addLine("Ready. Keep clear, the robot turns on the spot");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            aim.update();

            double turn = 0;
            if (gamepad1.aWasPressed()) turn = 30;
            if (gamepad1.bWasPressed()) turn = -30;
            if (gamepad1.yWasPressed()) turn = 90;
            if (gamepad1.xWasPressed()) turn = 5;
            if (turn != 0) {
                aim.aimRelative(turn);
                startError = turn;
                overshoot = 0;
                settleTime = 0;
                aimedBefore = false;
                timer.reset();
            }
            if (gamepad1.leftBumperWasPressed()) aim.reset();

            if (gamepad1.dpadRightWasPressed()) selected = (selected + 1) % NAMES.length;
            if (gamepad1.dpadLeftWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
            if (gamepad1.dpadUpWasPressed()) adjust(selected, STEPS[selected]);
            if (gamepad1.dpadDownWasPressed()) adjust(selected, -STEPS[selected]);

            if (aim.hasTarget()) {
                overshoot = Math.max(overshoot, -aim.getError() * Math.signum(startError));
                boolean aimed = aim.isAimed();
                // Restarts if it leaves the tolerance again, so this is when it last settled
                if (aimed && !aimedBefore) settleTime = timer.seconds();
                aimedBefore = aimed;
            }
            drive.drive(0, 0, aim.turnPower());

            telemetry.addLine("A = left 30  B = right 30  Y = left 90  X = left 5");
            telemetry.addLine("Left bumper = stop. Dpad left/right = pick gain, up/down = change");
            telemetry.addData("Changing", NAMES[selected]);
            telemetry.addData("KP", "%.4f", AutoAim.KP);
            telemetry.addData("KD", "%.4f", AutoAim.KD);
            telemetry.addData("KS", "%.3f", AutoAim.KS);
            telemetry.addData("Error", "%.2f", aim.hasTarget() ? aim.getError() : 0.0);
            telemetry.addData("Aimed", aim.isAimed());
            telemetry.addData("Settle time", "%.2f s", settleTime);
            telemetry.addData("Overshoot", "%.2f deg", overshoot);
            telemetry.update();

            TelemetryPacket packet = new TelemetryPacket();
            aim.addTelemetry(packet);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
        drive.stop();
        CommandScheduler.getInstance().reset();
    }

    private static void adjust(int gain, double amount) {
        if (gain == 0) AutoAim.KP = Math.max(0, AutoAim.KP + amount);
        if (gain == 1) AutoAim.KD = Math.max(0, AutoAim.KD + amount);
        if (gain == 2) AutoAim.KS = Math.max(0, AutoAim.KS + amount);
    }
}
