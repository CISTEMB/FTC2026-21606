package org.firstinspires.ftc.teamcode.Commands;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import com.seattlesolvers.solverslib.geometry.Rotation2d;
import com.seattlesolvers.solverslib.geometry.Translation2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotBase;
import org.firstinspires.ftc.teamcode.Subsystems.Drive;

import java.util.function.BooleanSupplier;

public class AutoAlignRyan extends CommandBase {

    private final FieldManager panelsField = PanelsField.INSTANCE.getField();


    private final Drive drive;
    private final BooleanSupplier isRedSupplier;
    private final Telemetry telemetry;

    public AutoAlignRyan(BooleanSupplier isRedSupplier, Drive drive, Telemetry telemetry) {
        this.drive = drive;
        this.isRedSupplier = isRedSupplier;
        this.telemetry = telemetry;
    }

    @Override
    public void execute() {
        //
        // Get current robot state
        //

        // Get current odom pose
        Pose odomPosition = drive.getPose();

        // Get current angle of turret

        //
        // Choose which hive to shoot at
        //

        boolean isRed = isRedSupplier.getAsBoolean();
        // TODO do something interesting with isRed and robot pose

        Pose target = null;
//        if (isRed) {
//            if (x < 48) {
//                // Audience hive
//            } else if (96 < x) {
//                // Scoring table hive
//            } else {
//                // No valid hive
//            }
//        } else {
//            if (x < 48) {
//                // Audience hive
//                target = new Pose(new Translation2d(TODO, TODO), new Rotation2d());
//            } else if (96 < x) {
//                // Scoring table hive
//            } else {
//                // No valid hive
//            }
//        }

        // Hardcode a hive
        target = new Pose(58, 84);

        if (target == null) {
            // No target select, do nothing
            return;
        }

        // We have a target!

        //
        // Calculate Turret to hive transformation (field centric)
        //

        Pose targetToOdom = target.minus(odomPosition);
        double targetDistance = targetToOdom.distance(new Pose(0,0));
        double turretAngleFieldFrameAngle = Math.atan2(targetToOdom.y(), targetToOdom.x());

        //
        // Determine how the Turret should move (field centric angle -> robot central angle)
        //

        double robotHeading = odomPosition.heading();
        double turretAngleRobotFrameAngle = turretAngleFieldFrameAngle - robotHeading;

        // Make sure the turret angle is +/- 180
        turretAngleRobotFrameAngle = Math.IEEEremainder(turretAngleRobotFrameAngle, Math.PI);


        //
        // Send it!
        //

        // Set the turret angle


        //
        // Panels
        //
        telemetry.addData("AutoAlign: robotHeading", robotHeading);
        telemetry.addData("AutoAlign: target", target);
        telemetry.addData("AutoAlign: targetToOdom", targetToOdom);
        telemetry.addData("AutoAlign: turretAngleFieldFrameAngle", turretAngleFieldFrameAngle);
        telemetry.addData("AutoAlign: turretAngleRobotFrameAngle", turretAngleRobotFrameAngle);


        double oldCursorHeading = panelsField.getCursorHeading();
        double oldCursorX = panelsField.getCursorX();
        double oldCursorY = panelsField.getCursorY();
        panelsField.moveCursor(odomPosition.x(), odomPosition.y()); //move cursor
        panelsField.setCursorHeading(turretAngleFieldFrameAngle); //rotate future shapes (radians via setCursorHeading)
        panelsField.line(20.0, 0.0);


        // Draw target
        panelsField.moveCursor(target.x(), target.y()); //move cursor
        panelsField.circle(5);


        panelsField.moveCursor(oldCursorX, oldCursorY); //move cursor
        panelsField.setCursorHeading(oldCursorHeading); //rotate future shapes (radians via setCursorHeading)

        // panelsField.update() //update drawing
    }
}
