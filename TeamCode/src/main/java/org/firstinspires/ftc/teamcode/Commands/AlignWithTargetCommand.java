package org.firstinspires.ftc.teamcode.Commands;

import static org.firstinspires.ftc.teamcode.pedro.Drawing.panelsField;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.gamepad.PanelsGamepad;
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
    private final FieldManager panelsField = PanelsField.INSTANCE.getField();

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
        goalTurretAngle = turret.getTrueTurretAngle();
    }

    @Override
    public void execute() {
        Pose robotPose = drive != null ? drive.getPose() : (vision != null && vision.getDrive() != null ? vision.getDrive().getPose() : null);
        if (robotPose == null || vision == null) return;

        // Determine active cell target based on Y field position:
        boolean red = isRed.getAsBoolean();
        double robotY = robotPose.y();
        Pose target;

        if (robotY < 48.0) {
            target = red ? Vision.redScoringCell : Vision.blueScoringCell;
        } else if (robotY > 96.0) {
            target = red ? Vision.redAudienceCell : Vision.blueAudienceCell;
        } else {
            // Neutral Zone (48 <= Y <= 96): No active target cell
            goalTurretAngle = 0.0;
            turret.setTurretAngle(goalTurretAngle);
            isAligned = false;
            if (telemetry != null) {
                telemetry.addData("Align: Target", "NEUTRAL (48-96 in) - No Target");
            }
            return;
        }


        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();

        // Absolute angle to goal in field coordinates
        double angleToGoalField = Math.toDegrees(Math.atan2(dy, dx));

        // Get robot heading in degrees
        double robotHeadingDegrees = Math.toDegrees(robotPose.heading());

        // Relative angle for the turret wrapped to [-135, 180] using constant-time math
        double relativeCCWAngle = Math.IEEEremainder(angleToGoalField - robotHeadingDegrees, 360.0);

        // Flip Angle Sign since turret clockwise is positive
        goalTurretAngle = -relativeCCWAngle;

        // Apply turret limits [-135, 180]
        goalTurretAngle = Math.max(-135.0, Math.min(180.0, goalTurretAngle));

        // Apply tracking
        turret.setAngleRaw(goalTurretAngle);

        // Alignment check: prioritize vision for fine confirmation if valid, otherwise check true potentiometer angle vs goal
        boolean currentlyAligned;
        if (vision.isValid()) {
            currentlyAligned = vision.isAligned();
        } else {
            currentlyAligned = Math.abs(turret.getTrueTurretAngle() - goalTurretAngle) < 2.5;
        }

        isAligned = onTargetDebouncer.calculate(currentlyAligned);

        if (telemetry != null) {
            telemetry.addData("Align: Goal Angle", goalTurretAngle);
            telemetry.addData("Align: True Angle", String.format(Locale.US, "%.1f deg", turret.getTrueTurretAngle()));
            telemetry.addData("Align: Error", String.format(Locale.US, "%.1f deg", turret.getAngleErrorDegrees()));
            telemetry.addData("Align: isAligned", isAligned);
            telemetry.addData("Align: Robot Pose", String.format(Locale.US, "%.1f, %.1f, %.1f deg", 
                    robotPose.x(), robotPose.y(), robotHeadingDegrees));
            telemetry.addData("Align: Target", String.format(Locale.US, "%.1f, %.1f", target.x(), target.y()));
            telemetry.addData("Align:angleToGoalField", angleToGoalField);

        }
        double oldCursorHeading = panelsField.getCursorHeading();
        double oldCursorX = panelsField.getCursorX();
        double oldCursorY = panelsField.getCursorY();
        panelsField.moveCursor(robotPose.x(), robotPose.y()); //move cursor
        panelsField.setCursorHeading(angleToGoalField); //rotate future shapes (radians via setCursorHeading)
        panelsField.line(20.0, vision.getTargetDistance());

        // Draw target
        panelsField.moveCursor(target.x(), target.y()); //move cursor
        panelsField.rect(15,5);


        panelsField.moveCursor(oldCursorX, oldCursorY); //move cursor
        panelsField.setCursorHeading(0); //rotate future shapes (radians via setCursorHeading)

    }

    @Override
    public boolean isFinished() {
        return false;
    }
    public boolean isAligned() {
        return isAligned;
    }
}
