package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.Libs.Commands;

public abstract class Auto extends AutoBase {

    @Autonomous(group = "Red", name = "RedFullAuto")
    public static class RedAuto extends Auto {
        @Override
        public void initialize() {
            super.initialize();
            setRedAlliance();
        }
    }

    @Autonomous(group = "Blue", name = "BlueFullAuto")
    public static class BlueAuto extends Auto {
        @Override
        public void initialize() {
            super.initialize();
            setBlueAlliance();
        }
    }


        private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

        private final Pose start = poseFactory.of(55.3807, 8.728, 90);
        private final Pose point1 = poseFactory.of(9.3954, 8.544, 270);
        private final Pose point1Control1 = poseFactory.of(23.5308, 45.4027, 0);
        private final Pose point1Control2 = poseFactory.of(15.1582, 17.7275, 0);
        private final Pose point2Start = poseFactory.of(9.3954, 8.544, 270);
        private final Pose point2 = poseFactory.of(56.879, 109.7323, 270);
        private final Pose point2Control1 = poseFactory.of(72.2637, 51.9862, 0);
        private final Pose point2Control2 = poseFactory.of(55.963, 23.2042, 0);
        private final Pose point3Start = poseFactory.of(56.879, 109.7323, 270);
        private final Pose point3 = poseFactory.of(46.2765, 124, 90);
        private final Pose point4Start = poseFactory.of(46.2765, 124, 90);
        private final Pose point4 = poseFactory.of(56.8275, 110.1971, 270);
        private final Pose point5 = poseFactory.of(9.1452, 109.8786, -179.6173);

        public Path startToGarden() {
            return Paths.curve(start, point1Control1, point1Control2, point1).linear(start, point1);
        }

        public Path gardenToShoot() {
            return Paths.curve(point2Start, point2Control1, point2Control2, point2).linear(point2Start, point2);
        }

        public Path shootToFlower() {
            return Paths.line(point3Start, point3).linear(point3Start, point3);
        }

        public Path flowerToShoot() {
            return Paths.line(point4Start, point4).linear(point4Start, point4);
        }

        public Path shootToPark() {
            return Paths.line(point4, point5).tangent();
        }



    @Override
    protected void configureCommands() {
        // Keep turret tracking target whenever AutoShoot isn't overriding it
        turret.setDefaultCommand(visionAlign());

        schedule(
            Commands.sequence(

                Commands.parallel(
                    visionAlign()
                ),
                // Shoot preloaded
                shootForSeconds(2.5),

                Commands.deadline(
                    Commands.sequence(
                        new FollowPathCommand(drive.getFollower(), startToGarden()),
                        new WaitCommand(750) // brief settle time to finish intaking
                    ),
                    intake.in()
                ),
                Commands.parallel(
                    new FollowPathCommand(drive.getFollower(), gardenToShoot()),
                    visionAlign()
                ),
                shootForSeconds(2.5),

                    Commands.deadline(
                            Commands.sequence(
                                    new FollowPathCommand(drive.getFollower(), shootToFlower()),
                                    new WaitCommand(750) // brief settle time to finish intaking
                            ),
                            intake.in(),
                            ramp.down()
                    ),
                    Commands.parallel(
                            new FollowPathCommand(drive.getFollower(), gardenToShoot()),
                            visionAlign()
                    ),
                    shootForSeconds(2.5),

                // park
                new FollowPathCommand(drive.getFollower(), shootToPark())
            )
        );
    }

    private Command shootForSeconds(double seconds) {
        return Commands.race(
            AutoShoot(),
            new WaitCommand((long) (seconds * 1000))
        );
    }
}