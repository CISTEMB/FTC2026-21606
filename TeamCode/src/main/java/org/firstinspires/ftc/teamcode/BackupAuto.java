package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

public abstract class BackupAuto extends AutoBase{
    @Autonomous(group = "Red", name = "RedBackUpAuto")
    @Disabled
    public static class AutoRedBack extends BackupAuto {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
        }
    }
    @Autonomous(group = "Blue", name = "BlueBackupAuto")
    @Disabled
    public static class AutoBlueBack extends BackupAuto {
        @Override
        public void initialize(){
            super.initialize();
            setBlueAlliance();
        }
    }


        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = flipPose(56, 8, 90);
        private final Pose path1 = flipPose(35, 8, 90);

        public Path movetoShoot() {
            return Paths.line(start, path1).linear(start, path1);
        }

    @Override
    protected void configureCommands() {
        schedule(
                AutoShoot()
        );
    }
}