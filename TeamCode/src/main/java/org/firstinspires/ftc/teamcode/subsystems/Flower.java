package org.firstinspires.ftc.teamcode.subsystems;

import static com.seattlesolvers.solverslib.command.Commands.run;
import static com.seattlesolvers.solverslib.command.Commands.runEnd;
import static com.seattlesolvers.solverslib.command.Commands.runOnce;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.SubsystemBase;

public class Flower extends SubsystemBase {
    private final Servo leftServo;
    private final Servo rightServo; //Tower Pro MG995, max
    private double activePos = 0.05;
    private double staticPos = 0.9;


    public Flower(HardwareMap hardwareMap) {
        leftServo = hardwareMap.get(Servo.class, "leftServo");
        rightServo = hardwareMap.get(Servo.class, "rightServo");

        leftServo.setDirection(Servo.Direction.REVERSE);
    }
    private void setPos(double pos) {
        rightServo.setPosition(pos);
        leftServo.setPosition(pos);
    }

    public Command setPosition(double pos) {
        return runOnce(() -> setPos(pos));
    }

    public Command resetPosition() {
        return run(() -> setPos(staticPos));
    }

    /** Moves to the live-adjustable active position (read when the command runs). */
    public Command activePosition() {
        return runOnce(() -> setPos(activePos));
    }

    /** Adjusts the active position live; clamped to [0, 1]. */
    public Command adjustActivePosition(double delta) {
        return runOnce(() -> activePos = Math.max(0, Math.min(1, activePos + delta)));
    }

    public void addTelemetry(TelemetryPacket packet) {

        packet.put("Flower Active Pos", activePos);
    }
}
