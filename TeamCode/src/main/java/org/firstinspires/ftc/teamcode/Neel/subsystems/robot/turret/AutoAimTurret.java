package org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;

/**
 * AutoTurret controls automatic aiming of a turret using odometry (PedroPathing)
 * and vision (Limelight AprilTags).
 * It embeds a {@link BasicTurret} to perform physical servo control and handles
 * position tracking, target selection, distance calculations, and vision fusion.
 */
public class AutoAimTurret {

    // Geometry Offsets
    public static double TURRET_FORWARD_OF_CENTER_IN = -9.74;
    public static double TURRET_LEFT_OF_CENTER_IN = 0.0;
    public static double TURRET_ZERO_FROM_FRONT_DEG = 180.0; // Angle facing backwards relative to robot front

    // Aiming Thresholds
    public static double AIM_TOLERANCE_DEG = 3.0;
    public static double VISION_DEADBAND_DEG = 1.0;
    public static double SERVO_SETTLE_MS = 120.0;
    public static double SERVO_DEG_PER_S = 500.0;
    public static double TAG_LOST_HOLD_S = 0.5;
    public static double TURN_DEADBAND_RAD_PER_S = 0.05;
    public static double OFFSET_SMOOTHING = 0.3;
    public static double MAX_OFFSET_DEG = 10.0;
    public static double POSE_JUMP_IN = 12.0;
    public static double POSE_JUMP_DEG = 20.0;
    public static double DISTANCE_SMOOTHING = 0.2;
    public static double DISTANCE_JUMP_IN = 24.0;



    // Subsystems
    private final BasicTurret basicTurret;
    private final Follower follower;
    private final LimelightVision vision;
    private Alliance alliance;

    private Position targetPos;
    private double calculatedTargetAngleDeg = 0.0;
    private double distanceToTargetInches = 0.0;
    private double angularVelocityCompensation = 0.0;

    private boolean aimKnown = false;
    private boolean visionActive;
    private String aimSource = "None";
    private double latency;
    private ElapsedTime latencyTimer = new ElapsedTime();
    private double p = 0.1;
    private double d = 0.0;
    private double lastVisionError = 0.0;
    private boolean haveLastVisionError = false;
    private double aimErrorDeg = 180.0;
    private final ElapsedTime clock = new ElapsedTime();
    private double servoSettledAt = 0.0;
    private double lastTagSeenAt = -1e9;
    private double odometryOffsetDeg = 0.0;
    private Pose lastPose = null;

    /**
     * Constructs AutoTurret using a HardwareMap and specified Alliance.
     */
    public AutoAimTurret(HardwareMap hardwareMap, Alliance alliance, Follower follower) {
        this.basicTurret = new BasicTurret(hardwareMap);
        this.alliance = alliance;

        this.follower = follower;

        this.vision = new LimelightVision(hardwareMap, alliance);
    }

    /**
     * Main update loop. Updates follower pose (if present), calculates
     * aiming angle, and commands the underlying BasicTurret.
     */
    public void update() {
        Pose robotPose = null;
        if (follower != null) {
          follower.updatePose();
          robotPose = follower.getPose();
        }
        update(robotPose);
    }

    /**
     * Main update loop given a specific robot pose.
     *
     * @param robotPose current robot pose (x, y, heading)
     */
    public void update(Pose robotPose) {

        if (follower != null && robotPose == null) {
            follower.updatePose();
            robotPose = follower.getPose();
        }

        if (robotPose == null || Double.isNaN(robotPose.getX()) || Double.isNaN(robotPose.getY())) {
            aimKnown = false;
            aimSource = "No Odometry";
            return;
        }

        // Query target position dynamically using FieldMapMetric (symmetric across colors)
       this.targetPos = FieldMap.getTargetFromPos(robotPose.getX(), robotPose.getY());

        // If target is null, the robot is under the hive: do not make any adjustment to the turret
        if (this.targetPos == null) {
            aimSource = "Under Hive (No Adjustment)";
            return;
        }

        if (lastPose != null && (Math.hypot(robotPose.getX() - lastPose.getX(), robotPose.getY() - lastPose.getY()) > POSE_JUMP_IN
                || Math.abs(normalizeDegrees(Math.toDegrees(robotPose.getHeading() - lastPose.getHeading()))) > POSE_JUMP_DEG)) {
            odometryOffsetDeg = 0.0;
            lastTagSeenAt = -1e9;
            haveLastVisionError = false;
        }
        lastPose = robotPose;

        OdometryAimData odometryAimData = aimWithOdometry(robotPose, this.targetPos);
        vision.update();

        // Fuse vision angle if valid, otherwise rely on odometry
        double now = clock.seconds();
        double current = basicTurret.getCurrentAngleDeg();
        if (vision.isTagVisible()) {
            lastTagSeenAt = now;
            this.calculatedTargetAngleDeg = current;
            double capturedAt = now - vision.getFrameAgeMs() / 1000.0;
            if (!vision.isNewFrame()) {
                aimSource = "Limelight (tag " + vision.getTagUsed() + ")";
            } else if (capturedAt < servoSettledAt) {
                aimSource = "Limelight (tag " + vision.getTagUsed() + ")";
            } else {
                // Vision provides relative offset to target
                double error = vision.getAngle();
                double change = haveLastVisionError ? lastVisionError - error : 0.0;
                lastVisionError = error;
                haveLastVisionError = true;
                smoothDistance(vision.getDistance());
                aimErrorDeg = Math.abs(error);
                double seenOffset = normalizeDegrees(current + error - odometryAimData.angleDegree);
                if (Math.abs(seenOffset) <= MAX_OFFSET_DEG) {
                    odometryOffsetDeg += OFFSET_SMOOTHING * normalizeDegrees(seenOffset - odometryOffsetDeg);
                } else {
                    odometryOffsetDeg = 0.0;
                }
                if (Math.abs(error) > VISION_DEADBAND_DEG) {
                    double step = error * p - change * d;
                    this.calculatedTargetAngleDeg = current + step;
                    servoSettledAt = now + SERVO_SETTLE_MS / 1000.0 + Math.abs(step) / SERVO_DEG_PER_S;
                }
                aimSource = "Limelight (tag " + vision.getTagUsed() + ")";
            }
        } else if (now - lastTagSeenAt < TAG_LOST_HOLD_S) {
            haveLastVisionError = false;
            this.calculatedTargetAngleDeg = current;
            aimSource = "Limelight (tag " + vision.getTagUsed() + ")";
        } else {
            haveLastVisionError = false;
            calculatedTargetAngleDeg = normalizeDegrees(odometryAimData.angleDegree + odometryOffsetDeg);
            smoothDistance(odometryAimData.distance);
            aimErrorDeg = Math.abs(normalizeDegrees(current - calculatedTargetAngleDeg));
            aimSource = "Odometry";
        }

        aimKnown = true;

        calculatedTargetAngleDeg += updateAngularVelocityCompensation();

        basicTurret.setAngle(clampAngle(calculatedTargetAngleDeg));
        // shooter.setDistance(distanceToTargetInches);
    }

    private void smoothDistance(double rawInches) {
        if (distanceToTargetInches <= 0 || Math.abs(rawInches - distanceToTargetInches) > DISTANCE_JUMP_IN) {
            distanceToTargetInches = rawInches;
        } else {
            distanceToTargetInches += DISTANCE_SMOOTHING * (rawInches - distanceToTargetInches);
        }
    }

    public double clampAngle(double angle) {
        if (angle > 180) {
            return angle -360;
        }
        if (angle < -180) {
            return angle + 360;
        }
        return angle;
    }
    public void updateLatency() {
        latency = Math.min(latencyTimer.seconds(), 0.1);
        latencyTimer.reset();
    }
    public double updateAngularVelocityCompensation() {
        updateLatency();
        if (this.follower == null) {
            this.angularVelocityCompensation = 0.0;
            return 0.0;
        }
        double angularV = this.follower.getAngularVelocity();
        if (Math.abs(angularV) < TURN_DEADBAND_RAD_PER_S) {
            angularV = 0.0;
        }
        this.angularVelocityCompensation = AngleUnit.DEGREES
            .fromRadians(-angularV * latency);
        return this.angularVelocityCompensation;
    }

    public OdometryAimData aimWithOdometry(Pose robotPose, Position targetPos) {
      OdometryAimData aimData = new OdometryAimData();

      // 1. Calculate turret world coordinates based on robot offsets
      double robotHeadingRad = robotPose.getHeading();
      double robotHeadingDeg = Math.toDegrees(robotHeadingRad);

      double turretWorldX = robotPose.getX()
          + TURRET_FORWARD_OF_CENTER_IN * Math.cos(robotHeadingRad)
          - TURRET_LEFT_OF_CENTER_IN * Math.sin(robotHeadingRad);
      double turretWorldY = robotPose.getY()
          + TURRET_FORWARD_OF_CENTER_IN * Math.sin(robotHeadingRad)
          + TURRET_LEFT_OF_CENTER_IN * Math.cos(robotHeadingRad);

      // 2. Compute distance and bearing from turret to target
      double dx = targetPos.unit.toInches(targetPos.x) - turretWorldX;
      double dy = targetPos.unit.toInches(targetPos.y) - turretWorldY;
      aimData.distance = Math.hypot(dx, dy);

      double targetBearingDeg = Math.toDegrees(Math.atan2(dy, dx));

      // 3. Compute target turret angle relative to robot heading
      aimData.angleDegree = normalizeDegrees(targetBearingDeg - robotHeadingDeg - TURRET_ZERO_FROM_FRONT_DEG);

      return aimData;
    }

    /**
     * Checks if the turret is aligned with the target within tolerance.
     */
    public boolean isAimed() {
        if (!aimKnown || !canReach()) {
            return false;
        }
        return aimErrorDeg <= AIM_TOLERANCE_DEG;
    }

    /**
     * Checks if the target angle is within the turret's reach.
     */

    public boolean canReach() {
        return basicTurret.canReach(calculatedTargetAngleDeg);
    }

    /**
     * Returns true if aiming solution is valid.
     */
    public boolean isAimKnown() {
        return aimKnown;
    }

    /**
     * Returns Position of current target.
     */
    public Position getTargetPos() {
        return targetPos;
    }

    /**
     * Returns distance to current target in inches.
     */
    public double getDistanceToTargetInches() {
        return distanceToTargetInches;
    }

    /**
     * Returns calculated target angle in degrees.
     */
    public double getCalculatedTargetAngleDeg() {
        return calculatedTargetAngleDeg;
    }

    /**
     * Returns internal BasicTurret subsystem.
     */
    public BasicTurret getBasicTurret() {
        return basicTurret;
    }

    /**
     * Returns internal Vision subsystem.
     */
    public LimelightVision getVision() {
        return vision;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        haveLastVisionError = false;
        odometryOffsetDeg = 0.0;
        if (vision != null) {
            vision.setAlliance(alliance);
        }
    }

    public boolean isVisionActive() {
        return visionActive;
    }

    public void setVisionActive(boolean visionActive) {
        this.visionActive = visionActive;
    }

    /**
     * Normalizes an angle in degrees into the range [-180, 180].
     */
    public static double normalizeDegrees(double angleDeg) {
        return AngleUnit.normalizeDegrees(angleDeg);
    }

    public double getP() {
        return p;
    }

    public void setP(double p) {
        this.p = p;
    }

    public double getD() {
        return d;
    }

    public void setD(double d) {
        this.d = d;
    }

    public boolean isTagVisible() {
        return vision.isTagVisible();
    }

    /**
     * Displays subsystem diagnostic telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (targetPos == null) {
            telemetry.addData("Target Position", "null");
        } else {
            telemetry.addData("Target Position", "(%.1f, %.1f)", targetPos.x, targetPos.y);
        }

        vision.addTelemetry(telemetry);

        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret Aim Source", aimSource);
        telemetry.addData("Aim Error", "%.1f°", aimErrorDeg);
        telemetry.addData("P / D", "%.3f / %.3f", p, d);
        telemetry.addData("Turret Target Angle", "%.1f°", calculatedTargetAngleDeg);
        telemetry.addData("Vision Angle", "%.1f°", vision.getAngle());
        telemetry.addData("Turret Current Angle", "%.1f°", basicTurret.getCurrentAngleDeg());
        telemetry.addData("Distance to Target", "%.1f in", distanceToTargetInches);
        telemetry.addData("Turret Aimed", isAimed() ? "READY" : "TURNING");
        telemetry.addData("Turn Compensation", this.angularVelocityCompensation);
        telemetry.addData("Update Latency", latency);
    }
}
