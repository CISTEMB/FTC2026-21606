package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

public abstract class BackupAuto extends AutoBase{
    @Autonomous(group = "Red", name = "RedBackUpAuto")
    public static class AutoRedBack extends BackupAuto {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
        }
    }
    @Autonomous(group = "Blue", name = "BlueBackupAuto")
    public static class AutoBlueBack extends BackupAuto {
        @Override
        public void initialize(){
            super.initialize();
            setBlueAlliance();
        }
    }


        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = flipPose(56, 8, 90);
        private final Pose path1 = flipPose(9.0457, 106.0675, 180);
        private final Pose path1Control1 = flipPose(23.7092, 33.5526, 0);

        public Path park() {
            return Paths.curve(start, path1Control1, path1).linear(start, path1);
        }

    @Override
    protected void configureCommands() {
        schedule(
                new WaitUntilCommand(this::isStarted),
                AutoShoot().withTimeout(10 * 1000),
                new FollowPathCommand(drive.getFollower(), park())
        );
    }
}