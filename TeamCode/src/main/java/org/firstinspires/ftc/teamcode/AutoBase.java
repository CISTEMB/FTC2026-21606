package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public abstract class AutoBase extends RobotBase {

    protected static final PoseFactory DEGREE_POSES = PoseFactory.degrees();

    public AutoBase() {
        this.isRed = this.getClass().getSimpleName().toLowerCase().contains("red");
    }

    @Override
    public void run() {
        super.run();

        Pose pose = drive.getFollower().pose();
        if (pose == null || (Math.hypot(pose.x(), pose.y()) < 0.1 && Math.abs(pose.heading()) < 0.01)) {
            return;
        }
        TeleOp.startPose = pose;
    }

    public Pose flipPose(Pose pose) {
        if (!isRed) {
            return new Pose(
                    144.0 - pose.x(),
                    144.0 - pose.y(),
                    flipAngle(Math.toDegrees(pose.heading()))
            );
        }
        return pose;
    }

    public Pose flipPose(double x, double y) {
        return flipPose(new Pose(x, y));
    }

    public Pose flipPose(double x, double y, double degrees) {
        return flipPose(DEGREE_POSES.of(x, y, degrees));
    }

    protected double flipAngle(double degrees) {
        double flippedDegrees = isRed ? (degrees + 180.0) : degrees;
        return Math.toRadians(flippedDegrees);
    }
}
