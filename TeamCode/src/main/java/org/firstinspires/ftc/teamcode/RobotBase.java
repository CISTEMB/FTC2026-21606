package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.RepeatCommand;

import org.firstinspires.ftc.teamcode.Commands.AlignWithTargetCommand;
import org.firstinspires.ftc.teamcode.Libs.CommandGamepad;
import org.firstinspires.ftc.teamcode.Libs.Commands;
import org.firstinspires.ftc.teamcode.Subsystems.Drive;
import org.firstinspires.ftc.teamcode.Subsystems.Feeder;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Lights;
import org.firstinspires.ftc.teamcode.Subsystems.Ramp;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Vision;

import java.util.function.DoubleSupplier;

@Configurable
public abstract class RobotBase extends CommandOpMode {
    public static double kTestRPM;
    public static boolean kTestMode;
    protected boolean isRed = false;

    // Subsystems
    protected Drive drive;
    protected Intake intake;
    protected Shooter shooter;
    protected Vision vision;
    protected Feeder feeder;
    protected Hood hood;
    protected Lights lights;
    protected Turret turret;
    protected Ramp ramp;

    // Operator Interface
    protected CommandGamepad commandGamepad1;
    protected CommandGamepad commandGamepad2;

    // Helpers
    protected JoinedTelemetry joinedTelemetry;

    @Override
    public void initialize() {
        commandGamepad1 = new CommandGamepad(gamepad1);
        commandGamepad2 = new CommandGamepad(gamepad2);

        reset();
        joinedTelemetry = new JoinedTelemetry(
                PanelsTelemetry.INSTANCE.getFtcTelemetry(),
                telemetry);

        drive = new Drive(hardwareMap, joinedTelemetry);
        shooter = new Shooter(hardwareMap, joinedTelemetry);
        intake = new Intake(hardwareMap, joinedTelemetry);
        turret = new Turret(hardwareMap, joinedTelemetry);
        vision = new Vision(hardwareMap, joinedTelemetry, drive, turret);
        feeder = new Feeder(hardwareMap, joinedTelemetry);
        hood = new Hood(hardwareMap);
        lights = new Lights(hardwareMap);
        ramp = new Ramp(hardwareMap);

        configureCommands();
    }

    protected abstract void configureCommands();

    @Override
    public void run() {
        org.firstinspires.ftc.teamcode.Libs.PanelsGamepadUtil.update(gamepad1, gamepad2);
        super.run();
        joinedTelemetry.update();
    }

    public void setRedAlliance() {
        drive.setAlliance(true);
        vision.setPipeline(Vision.Pipeline.kRedOnly);
        drive.setHeadingOffset(Math.toRadians(0));
        isRed = true;
    }

    public void setBlueAlliance() {
        drive.setAlliance(false);
        vision.setPipeline(Vision.Pipeline.kBlueOnly);
        drive.setHeadingOffset(Math.toRadians(180));
        isRed = false;
    }

    // Commands


    public Command visionAlign(DoubleSupplier rpmSupplier) {
        return Commands.parallel(
                turretTrack(),
                shooter.setRPM(rpmSupplier)
        );
    }

    public Command turretTrack() {
        return new AlignWithTargetCommand(turret, vision, drive, () -> isRed, joinedTelemetry);
    }

    public Command IntakeOut() {
        return Commands.parallel(
                intake.out(),
                feeder.out());
    }

    private double latchedRPM;
    private double latchedDistance;

    public Command AutoShoot() {
        return Commands.sequence(
                Commands.runOnce(() -> {
                    latchedDistance = drive.getTargetDistance();
                    if (kTestMode) {
                        latchedRPM = kTestRPM;
                    } else {
                        latchedRPM = drive.getShooterRPM();
                    }
                }),
                Commands.race(
                        visionAlign(() -> {
                            double rpm;
                            if (kTestMode) {
                                rpm = kTestRPM;
                            } else {
                                rpm = drive.getShooterRPM();
                            }
                            if (rpm < 0.1) {
                                return latchedRPM;
                            }
                            latchedRPM = rpm;
                            return latchedRPM;
                        }),
                        new RepeatCommand(
                                Commands.race(
                                        new ConditionalCommand(
                                                hood.up(),
                                                hood.down(),
                                                () -> latchedDistance > 110
                                        ),
                                        Commands.sequence(
                                                Commands.race(
                                                        feeder.stage(),
                                                        Commands.waitUntil(() -> shooter.isAtGoalRPM())
                                                ),
                                                Commands.parallel(
                                                        intake.feed(),
                                                        feeder.in()
                                                ).interruptOn(() -> shooter.hasShoot())
                                        )
                                )
                        )
                )
        );
    }
}
