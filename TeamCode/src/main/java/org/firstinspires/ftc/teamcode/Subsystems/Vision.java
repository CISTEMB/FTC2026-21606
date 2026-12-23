package org.firstinspires.ftc.teamcode.Subsystems;

import static java.lang.Math.tan;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;


public class Vision extends SubsystemBase {
    public enum Pipeline {
        kBlueOnly(1),
        kRedOnly(2),
        kBoth(3);

        public final int pipeline;
        Pipeline(int pipeline) {
            this.pipeline = pipeline;
        }
    }

    // Cell Coordinates
    public static final Pose redAudienceCell = new Pose(57.5, 57.5, 0);
    public static final Pose redScoringCell = new Pose(57.5, 84.0, 0);
    public static final Pose blueAudienceCell = new Pose(84.0, 84.0, 0);
    public static final Pose blueScoringCell = new Pose(84.0, 57.5, 0);

    // Turret-Mounted Camera Geometry (in inches)
    public static double camXOffset = .486; // forward from center of turret bearing to lens
    public static double camYOffset = 0.0; // Inches left + ot right - from turret bearing
    public static double turretXOffset = -2.264; // Inches forward + or  back of center of turret bearing from robot center
    public static double turretYOffset = 0.0; // Inches left + or right - of turret bearing center from robot center
    // Pose fusion tuning
    public static double visionAlpha = 0.10;  // 10% vision blend per valid frame
    public static double maxZDeviation = 0.08;  // Reject frames if Z deviation > 0.08 meters
    public static double maxTurretVel = 120.0; // Reject frames during fast turret sweeps

    // Hardware
    private final Limelight3A limelight;
    private Drive drive;
    private Turret turret;
    //
    private final InterpLUT rpmLookup = new InterpLUT();
    private LLResult lastResult;
    private final Telemetry telemetry;
    private boolean megaTag2Enabled = true;
    private boolean isRedAlliance = true;
    private boolean targetAudienceSide = true;

    // Update Limelight orientation in background to remove lag in main loop
    private final ExecutorService limelightExecutor = Executors.newSingleThreadExecutor();
    private double lastSentHeadingDeg = Double.NaN;
    private long lastSentHeadingTimeMs = 0;
    private long lastTelemetryTimeMs = 0;

    public Vision(HardwareMap hw, Telemetry telemetry) {
        this(hw, telemetry, null, null);
    }

    public Vision(HardwareMap hw, Telemetry telemetry, Drive drive) {
        this(hw, telemetry, drive, null);
    }

    public Vision(HardwareMap hw, Telemetry telemetry, Drive drive, Turret turret) {
        this.drive = drive;
        this.turret = turret;
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.start();

        //Lookup table values
        rpmLookup.add(-100,0);
        rpmLookup.add(24.2, 1400);
        rpmLookup.add(32.2, 1905);
        rpmLookup.add(33.5, 1910);
        rpmLookup.add(34.2, 1905);
        rpmLookup.add(35.01, 1905);
        rpmLookup.add(38.01, 1915);
        rpmLookup.add(40.4, 1920);
        rpmLookup.add(42.8, 1930);
        rpmLookup.add(44.7, 1940);
        rpmLookup.add(54.93, 2100);
        rpmLookup.add(1000,0);
        rpmLookup.createLUT();

        this.telemetry = telemetry;
    }

    private void updateLimelightOrientationAsync(double cameraHeadingDeg) {
        long now = System.currentTimeMillis();
        //Only send orientation if the robot turned more than 0.5 degrees or after 50ms
        if (Double.isNaN(lastSentHeadingDeg)
                || Math.abs(cameraHeadingDeg - lastSentHeadingDeg) > 0.5
                || (now - lastSentHeadingTimeMs) > 50) {
            lastSentHeadingDeg = cameraHeadingDeg;
            lastSentHeadingTimeMs = now;
            limelightExecutor.submit(() -> {
                try {
                    limelight.updateRobotOrientation(cameraHeadingDeg);
                } catch (Exception ignored) {}
            });
        }
    }

    public void setDrive(Drive drive) {
        this.drive = drive;
    }

    public Drive getDrive() {
        return drive;
    }

    public void setAlliance(boolean isRed) {
        this.isRedAlliance = isRed;
        this.targetAudienceSide = isRed;
    }

    public void toggleHiveTarget() {
        targetAudienceSide = !targetAudienceSide;
    }

    public void setTargetAudienceSide(boolean audienceSide) {
        this.targetAudienceSide = audienceSide;
    }

    public Pose getActiveTarget() {
            if (isRedAlliance) {
                return targetAudienceSide ? redAudienceCell : redScoringCell;
            } else {
                return targetAudienceSide ? blueAudienceCell : blueScoringCell;
            }
    }

    public void setPipeline(Pipeline pipeline) {
        limelight.pipelineSwitch(pipeline.pipeline);
    }

    public boolean isValid() {
        return lastResult != null && lastResult.isValid();
    }

    public int pipeline(){
        if (!isValid()){
            return 1;
        }
        return lastResult.getPipelineIndex();
    }

    public boolean updatePoseWithMegaTag2() {
        if (drive == null || drive.getFollower() == null || !isValid()) {
            return false;
        }

        Pose3D camPose = lastResult.getBotpose_MT2();
        boolean enoughTags = lastResult.getFiducialResults().size() >= 2;
        boolean hiveAtRest = camPose != null && Math.abs(camPose.getPosition().z) < maxZDeviation;
        double turretVel = turret != null ? turret.getAngularVelocityDps() : 0;
        boolean turretSteady = Math.abs(turretVel) < maxTurretVel;

        if (!enoughTags || !hiveAtRest || !turretSteady) {
            return false;
        }

        double robotHeadingRad = drive.getFollower().pose().heading();
        double turretAngleCCWRad = turret != null ? -Math.toRadians(turret.getTurretAngle()) : 0;
        double cameraHeadingRad = robotHeadingRad + turretAngleCCWRad;

        // Convert Limelight meters (center origin) to Pedro inches (bottom-left corner origin)
        double camFieldX = (camPose.getPosition().toUnit(DistanceUnit.INCH).x) + 72.0;
        double camFieldY = (camPose.getPosition().toUnit(DistanceUnit.INCH).y) + 72.0;

        // Check field bounds
        if (camFieldX < 0 || camFieldX > 144 || camFieldY < 0 || camFieldY > 144) {
            return false;
        }

        // Rotate camera to turret offset into field coordinates
        double camOffsetX = camXOffset * Math.cos(cameraHeadingRad)
                - camYOffset * Math.sin(cameraHeadingRad);
        double camOffsetY = camXOffset * Math.sin(cameraHeadingRad)
                + camYOffset * Math.cos(cameraHeadingRad);

        // Rotate turret to robot-center offset into field coordinates
        double turretOffsetX = turretXOffset * Math.cos(robotHeadingRad)
                - turretYOffset * Math.sin(robotHeadingRad);
        double turretOffsetY = turretXOffset * Math.sin(robotHeadingRad)
                + turretYOffset * Math.cos(robotHeadingRad);

        double visionRobotX = camFieldX - camOffsetX - turretOffsetX;
        double visionRobotY = camFieldY - camOffsetY - turretOffsetY;

        Pose current = drive.getFollower().pose();
        drive.getFollower().setPose(new Pose(
                current.x() * (1.0 - visionAlpha) + visionRobotX * visionAlpha,
                current.y() * (1.0 - visionAlpha) + visionRobotY * visionAlpha,
                current.heading()
        ));
        return true;
    }

    public double getHorizontalAngle() {
        if (isValid()) {
            return lastResult.getTx();
        }

        return 0;
    }

    public double getTargetDistance() {
        if (!isValid()) {
            return 0;
        }

        double h2 = 53.5;
        double h1 = 14.993;
        double a2 = 45;
        double a1 = lastResult.getTy();
        return (h2 - h1) / tan((a1 + a2) * 0.017453292519943295);
    }

    public double getShooterRPM() {
        double distance = getTargetDistance();

        if (isValid()) {
            if (0<=distance && distance<=150) {
                return rpmLookup.get(distance);
            }
        }

        return 0;
    }

    public boolean isAligned() {
        if(isValid()) {
            return Math.abs(getHorizontalAngle()) < 2.5;
        }

        return false;
    }

    public LLResult getLatestResult() {
        return lastResult;
    }

    @Override
    public void periodic() {
        lastResult = limelight.getLatestResult();

        if (drive != null && drive.getFollower() != null) {
            double robotHeadingRad = drive.getFollower().pose().heading();
            double turretAngleCCWRad = turret != null ? -Math.toRadians(turret.getTurretAngle()) : 0;
            double cameraHeadingRad = robotHeadingRad + turretAngleCCWRad;

            // Feed orientation in background without blocking main loop
            updateLimelightOrientationAsync(Math.toDegrees(cameraHeadingRad));

            if (isValid()) {
                // Auto switch active cell based on which AprilTag cluster is visible
                for (FiducialResult tag : lastResult.getFiducialResults()) {
                    int id = tag.getFiducialId();
                    if (isRedAlliance) {
                        if (id >= 30 && id <= 33) targetAudienceSide = false;
                        else if (id >= 34 && id <= 37) targetAudienceSide = true;
                    } else {
                        if (id >= 38 && id <= 41) targetAudienceSide = true;
                        else if (id >= 42 && id <= 45) targetAudienceSide = false;
                    }
                }
            }

            if (megaTag2Enabled) {
                updatePoseWithMegaTag2();
            }
        }

        long now = System.currentTimeMillis();
        if (now - lastTelemetryTimeMs > 100) { //Only update telemetry 10 times a second to avoid lag
            lastTelemetryTimeMs = now;
            telemetry.addData("Vision:isValid", isValid());
            telemetry.addData("Vision:TargetDistance", getTargetDistance());
            telemetry.addData("Vision:ShooterRPM", getShooterRPM());
            telemetry.addData("Vision:Aligned", isAligned());
            telemetry.addData("Vision:Alliance", isRedAlliance ? "RED" : "BLUE");
            telemetry.addData("Vision:TargetCell", targetAudienceSide ? "AUDIENCE" : "SCORING");

            if (isValid() && lastResult.getBotposeTagCount() > 0) {
                telemetry.addData("Vision:MT2:Tags", lastResult.getBotposeTagCount());
            }
        }
    }
}

