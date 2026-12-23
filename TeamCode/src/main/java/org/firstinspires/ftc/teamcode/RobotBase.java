package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.RepeatCommand;

import org.firstinspires.ftc.teamcode.Commands.AlignWithTargetCommand;
import org.firstinspires.ftc.teamcode.Commands.AnalogTurretCommand;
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
    public static double kTestRPM = 4775;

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
        hood = new Hood(hardwareMap, joinedTelemetry);
        lights = new Lights(hardwareMap, joinedTelemetry);
        ramp = new Ramp(hardwareMap, joinedTelemetry);

        configureCommands();
    }

    protected abstract void configureCommands();

    @Override
    public void run() {
        super.run();
        joinedTelemetry.update();
    }

    public void setRedAlliance() {
        vision.setAlliance(true);
        vision.setPipeline(Vision.Pipeline.kRedOnly);
        drive.setHeadingOffset(Math.toRadians(0));
        isRed = true;
    }

    public void setBlueAlliance() {
        vision.setAlliance(false);
        vision.setPipeline(Vision.Pipeline.kBlueOnly);
        drive.setHeadingOffset(Math.toRadians(180));
        isRed = false;
    }

    // Commands
    
    /**
     * Combines turret tracking and shooter RPM control.
     */
    public Command visionAlign(DoubleSupplier rpmSupplier) {
        return Commands.parallel(
                turretTrack(),
                shooter.setRPM(rpmSupplier)
        );
    }

    /**
     * Turret-only tracking command using robot position.
     */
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
                latchedDistance = vision.getTargetDistance();
                latchedRPM = vision.getShooterRPM();
            }),
            Commands.race(
                visionAlign(() -> {
                    double rpm = vision.getShooterRPM();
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
