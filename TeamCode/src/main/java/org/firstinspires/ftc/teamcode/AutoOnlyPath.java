package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import org.firstinspires.ftc.teamcode.Libs.Commands;

public abstract class AutoOnlyPath extends AutoBase {
    @Autonomous(name = "AutoPath Red", group = "Autonomous")
    @Disabled
    public static class RedAuto extends AutoOnlyPath {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
            drive.getFollower().setPose(start);
        }
    }
    @Autonomous(name = "AutoPath Blue", group = "Autonomous")
    @Disabled
    public static class BlueAuto extends AutoOnlyPath {
        @Override
        public void initialize() {
            super.initialize();
            setBlueAlliance();
            drive.getFollower().setPose(start);
        }
    }


    public final Pose start = flipPose(61.5, 88.8457, 90);
    private final Pose path1End = flipPose(61.64, 133.58, 180);
    private final Pose path1Control1 = flipPose(65.31, 88.02, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1End).linear(start, path1End);
    }

    @Override
    protected void configureCommands() {
        // Schedule the autonomous routine
        schedule(
            Commands.sequence(
                new WaitUntilCommand(this::isStarted),
                new FollowPathCommand(drive.getFollower(), path1())
            )
        );
    }
}
