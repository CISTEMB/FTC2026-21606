package org.firstinspires.ftc.teamcode.pedro;

import android.provider.Settings;

import com.bylazar.field.CanvasRotation;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;

/**
 * Handles the drawing of robot pose and paths on Panels Dashboard for Pedro 3.0.
 *
 * @author Lazar - 19234
 * @version 1.1, 5/19/2025
 */
public class Drawing {
    public static final double ROBOT_RADIUS = 9.0;
    public static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final Style robotLook = new Style(
            "", "#3F51B5", 0.75
    );

    /**
     * Prepares Panels Field using Pedro Pathing presets.
     */

    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

    }

    /**
     * Draws follower position and debug info.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        if (follower == null) return;
        drawRobot(follower.pose(), robotLook);
        sendPacket();
    }

    /**
     * Draws a robot at a specified Pose with a specified style.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        double heading = pose.heading();
        double x1 = pose.x() + (Math.cos(heading) * ROBOT_RADIUS) / 2.0;
        double y1 = pose.y() + (Math.sin(heading) * ROBOT_RADIUS) / 2.0;
        double x2 = pose.x() + Math.cos(heading) * ROBOT_RADIUS;
        double y2 = pose.y() + Math.sin(heading) * ROBOT_RADIUS;

        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * Draws a robot at a specified Pose with default style.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    /**
     * Draws a Path with a specified style.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style) {
        if (path == null || path.curve == null) return;

        panelsField.setStyle(style);
        Vector2D startPt = path.curve.get(0.0);
        panelsField.moveCursor(startPt.x(), startPt.y());

        int samples = 20;
        for (int i = 1; i <= samples; i++) {
            double t = (double) i / samples;
            Vector2D pt = path.curve.get(t);
            panelsField.line(pt.x(), pt.y());
        }
    }

    /**
     * Sends current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }
}
