package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.util.Debouncer;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

import java.util.Locale;
import java.util.function.BooleanSupplier;

@Configurable
public class AlignWithTargetCommand extends CommandBase {
    public static double kDebouncerSeconds = 0.25;
    private final Debouncer onTargetDebouncer = new Debouncer(kDebouncerSeconds * 1000, Debouncer.DebounceType.Both);
    private final Turret turret;
    private final Vision vision;
    private final Drive drive;
    private final BooleanSupplier isRed;
    private final Telemetry telemetry;
    private boolean isAligned;
    private double goalTurretAngle;

    public AlignWithTargetCommand(Turret turret, Vision vision, Drive drive, BooleanSupplier isRed, Telemetry t) {
        this.turret = turret;
        this.vision = vision;
        this.drive = drive;
        this.isRed = isRed;
        this.telemetry = t;
        addRequirements(turret);
    }

    @Override
    public void initialize() {
        onTargetDebouncer.reset(false);
        isAligned = false;
        goalTurretAngle = turret.getTurretAngle();
    }

    @Override
    public void execute() {
        Pose robotPose = drive != null ? drive.getPose() : (vision != null && vision.getDrive() != null ? vision.getDrive().getPose() : null);
        if (robotPose == null || vision == null) return;

        // Active target point from Vision (What Hive is Up)
        Pose target = vision.getActiveTarget();

        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();

        // Absolute angle to goal in field coordinates
        double angleToGoalField = Math.toDegrees(Math.atan2(dy, dx));

        // Get robot heading in degrees
        double robotHeadingDegrees = Math.toDegrees(robotPose.heading());

        // Relative angle for the turret (TargetFieldAngle - RobotHeading = Counterclockwise offset)
        double relativeAngleCCW = angleToGoalField - robotHeadingDegrees;

        // Keep turret between -180, 180
        while (relativeAngleCCW > 180.0) relativeAngleCCW -= 360.0;
        while (relativeAngleCCW < -180.0) relativeAngleCCW += 360.0;

        // Flip Angle Sign since turret clockwise is positive
        goalTurretAngle = -relativeAngleCCW;

        // Apply turret limits
        goalTurretAngle = Math.max(-Turret.kMaxTurretTurn, Math.min(Turret.kMaxTurretTurn, goalTurretAngle));

        // Apply tracking
        turret.setTurretAngle(goalTurretAngle);

        // Alignment check: prioritize vision for fine confirmation if valid, otherwise check if turret is at the calculated target angle.
        boolean currentlyAligned;
        if (vision.isValid()) {
            currentlyAligned = vision.isAligned();
        } else {
            currentlyAligned = Math.abs(turret.getTurretAngle() - goalTurretAngle) < 2.5;
        }

        isAligned = onTargetDebouncer.calculate(currentlyAligned);

        if (telemetry != null) {
            telemetry.addData("Align: Goal Angle", goalTurretAngle);
            telemetry.addData("Align: isAligned", isAligned);
            telemetry.addData("Align: Robot Pose", String.format(Locale.US, "%.1f, %.1f, %.1f deg", 
                    robotPose.x(), robotPose.y(), robotHeadingDegrees));
            telemetry.addData("Align: Target", String.format(Locale.US, "%.1f, %.1f", target.x(), target.y()));
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    public boolean isAligned() {
        return isAligned;
    }
}
