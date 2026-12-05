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


    // Max degrees the turret moves per loop at full stick deflection should tune to driver feel
    public static double maxDegreesPerLoop = 2.5;

    public AnalogTurretCommand(Turret turret, Gamepad gamepad) {
        this.turret = turret;
        this.gamepad = gamepad;
        addRequirements(turret); // Interrupts vision alignment while active
    }

    @Override
    public void execute() {
        double rawInput = gamepad.left_stick_x;
        double curvedInput = Math.copySign(rawInput * rawInput, rawInput);

        turret.adjustTurretAngle(curvedInput * maxDegreesPerLoop);
    }

    @Override
    public boolean isFinished() {
        return false; // Runs continuously until the stick returns to center
    }
}
