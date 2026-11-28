//package org.firstinspires.ftc.teamcode;
//
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.api.Paths.line;
//
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.seattlesolvers.solverslib.command.Command;
//import com.seattlesolvers.solverslib.command.WaitCommand;
//import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
//
//import org.firstinspires.ftc.teamcode.Libs.Commands;
//
//public abstract class Auto extends AutoBase {
//
//    @Autonomous(group = "Red", name = "RedFullAuto")
//    public static class RedAuto extends Auto {
//        @Override
//        public void initialize() {
//            super.initialize();
//            setRedAlliance();
//            setupPaths();
//        }
//    }
//
//    @Autonomous(group = "Blue", name = "BlueFullAuto")
//    public static class BlueAuto extends Auto {
//        @Override
//        public void initialize() {
//            super.initialize();
//            setBlueAlliance();
//            setupPaths();
//        }
//    }
//
//    private Pose startPose;
//    private Pose shootPose1;
//    private Pose intakeApproach1;
//    private Pose intakePick1;
//    private Pose parkPose;
//
//    // --- Pedro Paths ---
//    private Path toShoot1Path;
//    private Path toIntake1Path;
//    private Path backToShoot2Path;
//    private Path parkPath;
//
//    protected void setupPaths() {
//        startPose       = flipPose(132,  8, 90.0);
//        shootPose1      = flipPose(132,  8, 90.0);
//        intakeApproach1 = flipPose(95,  14, 270);
//        intakePick1     = flipPose(95,  10, 270);
//        parkPose        = flipPose(138,  35, 90.0);
//
//        // Set the Follower's initial pose on the field
//        drive.getFollower().setPose(startPose);
//
//        // 2. Curved path to first game-piece cluster
//        toIntake1Path = curve(shootPose1, intakeApproach1, intakePick1);
//        // 3. Return from first pickup to scoring position
//        backToShoot2Path = curve(intakePick1, intakeApproach1, shootPose1);
//        // 6. Drive to final park zone
//        parkPath = line(shootPose1, parkPose);
//    }
//
//    @Override
//    protected void configureCommands() {
//        // Keep turret tracking target whenever AutoShoot isn't overriding it
//        turret.setDefaultCommand(visionAlign());
//
//        schedule(
//            Commands.sequence(
//
//                Commands.parallel(
//                    visionAlign()
//                ),
//                // Shoot preloaded
//                shootForSeconds(2.5),
//
//                Commands.deadline(
//                    Commands.sequence(
//                        new FollowPathCommand(drive.getFollower(), toIntake1Path),
//                        new WaitCommand(750) // brief settle time to finish intaking
//                    ),
//                    intake.in()
//                ),
//                Commands.parallel(
//                    new FollowPathCommand(drive.getFollower(), backToShoot2Path),
//                    visionAlign()
//                ),
//                shootForSeconds(2.5),
//
//                // park
//                new FollowPathCommand(drive.getFollower(), parkPath)
//            )
//        );
//    }
//
//    private Command shootForSeconds(double seconds) {
//        return Commands.race(
//            AutoShoot(),
//            new WaitCommand((long) (seconds * 1000))
//        );
//    }
//}