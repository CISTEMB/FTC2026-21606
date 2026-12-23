package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import java.util.function.DoubleSupplier;

@Configurable
public class AnalogTurretCommand extends CommandBase {
    private final Turret turret;
    private final Gamepad gamepad;

    public AnalogTurretCommand(Turret turret, Gamepad gamepad) {
        this.turret = turret;
        this.gamepad = gamepad;
        addRequirements(turret); // Interrupts vision alignment while active
    }

    @Override
    public void execute() {
        double rawInput = gamepad.left_stick_x;
        if (Math.abs(rawInput) < 0.05) {
            rawInput = 0.0;
        }

        double targetAngle = rawInput * Turret.kMaxTurretTurn;
        turret.setTurretAngle(targetAngle);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
