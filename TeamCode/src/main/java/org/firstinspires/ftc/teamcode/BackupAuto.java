package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;


public abstract class BackupAuto extends AutoBase {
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
        public void initialize() {
            super.initialize();
            setBlueAlliance();
        }
    }

    @Override
    protected void configureCommands() {
        schedule(
                AutoShoot()
        );
    }
}