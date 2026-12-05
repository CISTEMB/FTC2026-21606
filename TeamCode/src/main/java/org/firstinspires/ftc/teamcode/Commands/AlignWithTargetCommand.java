package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.util.Debouncer;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;


@Configurable
public class AlignWithTargetCommand extends CommandBase {
    public static double kDebouncerSeconds = 0.25;
    public static double kVisionOffset = -.5;
    public static double kTrackGain = 0.7;

    private final Debouncer onTargetDebouncer = new Debouncer(kDebouncerSeconds*1000, Debouncer.DebounceType.Both);

    private final Turret turret;
    private final Vision vision;
    private final Telemetry telemetry;
    private boolean isAligned;
    double goalTurretAngle;

    //private double minPower = Double.NaN;


    public AlignWithTargetCommand(Turret turret, Vision vision, Telemetry t) {
        this.turret = turret;
        this.telemetry = t;
        this.vision = vision;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        onTargetDebouncer.reset(false);
        isAligned = false;
        onTargetDebouncer.calculate(false);
        goalTurretAngle = turret.getTurretAngle();
    }

    @Override
    public void execute() {
        if (vision.isValid()) {
            double angle = vision.getHorizontalAngle()-kVisionOffset;
            goalTurretAngle = turret.getTurretAngle() + (angle * kTrackGain);

            if (goalTurretAngle > Turret.maxTurretRange) {
                goalTurretAngle -= 360;
            } else if (goalTurretAngle < 0) {
                goalTurretAngle += 360;
            }
            turret.setTurretAngle(goalTurretAngle);

            telemetry.addData("AlignWithTarget: Turret Goal", goalTurretAngle);
        } else {
            goalTurretAngle = 0.5;
        }
        isAligned = onTargetDebouncer.calculate(vision.isAligned());
        telemetry.addData("AlignWithTarget: isAligned", isAligned);
    }


    @Override
    public boolean isFinished() {
        return false;
    }
}