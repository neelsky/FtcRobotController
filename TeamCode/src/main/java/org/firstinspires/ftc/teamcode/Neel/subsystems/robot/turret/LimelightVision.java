package org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class LimelightVision {

  public static int LIMELIGHT_PIPELINE = 0;
  public static double MAX_CAMERA_FRAME_AGE_MS = 300.0;


  private final Limelight3A limelight;
  private Alliance alliance;


  private boolean tagVisible = false;
  private int tagUsed = 0;
  private double distanceToTarget = -1;
  private double angleToTarget = 0;
  private boolean freshTag = false;
  private double frameAgeMs = 1e9;
  private long lastFrameTime = -1;
  private boolean newFrame = false;

  private final List<Integer> tagPriority = Arrays.asList(
          32, 31, 33, 30,
          35, 36, 34, 37,
          40, 39, 41, 38,
          43, 44, 42, 45
  );
  private final Map<Integer, Integer> tagPriorityMap = new HashMap<Integer, Integer>();
  private final Map<Integer, Double> tagOffsetMap = new HashMap<Integer, Double>();

  private ArrayList<Integer> fidOrder = new ArrayList<>();
  private LLResultTypes.FiducialResult fidResult;

  public LimelightVision(HardwareMap hardwareMap, Alliance alliance) {
    this.alliance = alliance;
    limelight = hardwareMap.get(Limelight3A.class, "limelight");
    limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
    limelight.start();

    for (int i = 0; i < tagPriority.size(); i++) {
      tagPriorityMap.put(tagPriority.get(i), i);
    }
    double[] offsets = {-0.17, -0.07, 0.07, 0.17};
    for (int id = 30; id <= 45; id++) {
      tagOffsetMap.put(id, offsets[(id - 30) % 4]);
    }
  }

  public void update() {
    // compute the angle and distance.
    LLResult result = limelight.getLatestResult();
    newFrame = false;
    if (result == null || !result.isValid()) {
      this.tagVisible = false;
      this.freshTag = false;
      return;
    }

    long frameTime = result.getControlHubTimeStampNanos();
    newFrame = frameTime != lastFrameTime;
    lastFrameTime = frameTime;
    frameAgeMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
    freshTag = frameAgeMs <= MAX_CAMERA_FRAME_AGE_MS;
    if (!freshTag) {
      this.tagVisible = false;
      return;
    }

    List<LLResultTypes.FiducialResult> fiducials = new ArrayList<>();
    for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
      if (alliance.isHiveTag(fiducial.getFiducialId()) && tagPriorityMap.containsKey(fiducial.getFiducialId())) {
        fiducials.add(fiducial);
      }
    }
    if (fiducials.size() == 0) {
      this.tagVisible = false;
      return;
    }
    fiducials.sort((a, b) -> Integer.compare(tagPriorityMap.get(a.getFiducialId()), tagPriorityMap.get(b.getFiducialId())));
    fidOrder.clear();
    for (LLResultTypes.FiducialResult fiducial : fiducials) {
      fidOrder.add(fiducial.getFiducialId());
    }

    for (LLResultTypes.FiducialResult fiducial : fiducials) {
      Pose3D pose = fiducial.getTargetPoseRobotSpace();
      if (pose == null) {
        continue;
      }
      fidResult = fiducial;
      Position position = pose.getPosition();
      Double offset = this.tagOffsetMap.get(fiducial.getFiducialId());
      if (offset == null) offset = 0.0;
      double offsetAngleCoeff = Math.cos(pose.getOrientation().getYaw(AngleUnit.RADIANS));
      double x = DistanceUnit.METER.fromUnit(position.unit, position.x) - offset * offsetAngleCoeff;
      double y = DistanceUnit.METER.fromUnit(position.unit, position.z);
      this.angleToTarget = -AngleUnit.DEGREES.fromRadians(Math.atan2(x, y));
//      this.angleToTarget = -fiducial.getTargetXDegrees();
      this.distanceToTarget = DistanceUnit.INCH.fromMeters(Math.hypot(x, y));
      this.tagUsed = fiducial.getFiducialId();
      this.tagVisible = true;
      return;
    }
    this.tagVisible = false;
  }

  public void addTelemetry(Telemetry telemetry) {
    telemetry.addData("Alliance", "%s", alliance);
    telemetry.addData("Fid Order", "%s", fidOrder.toString());


    if (fidResult == null) {
      return;
    }
    telemetry.addData("Fid target degrees", "x:%.2f, y:%.2f", fidResult.getTargetXDegrees(), fidResult.getTargetYDegrees());
    if (fidResult.getRobotPoseTargetSpace() == null) {
      return;
    }
    Position pose = fidResult.getRobotPoseTargetSpace().getPosition();
    YawPitchRollAngles orient = fidResult.getRobotPoseTargetSpace().getOrientation();
    telemetry.addData("Pose", "%s", pose.toString());
    telemetry.addData("Orientation", "%s", orient.toString());

  }

  public boolean isTagVisible() {
    return tagVisible;
  }

  public double getDistance() {
    return distanceToTarget;
  }

  public double getAngle() {
    return angleToTarget;
  }

  public boolean isNewFrame() {
    return newFrame;
  }

  public boolean hasFreshTag() {
    return freshTag;
  }

  public int getTagUsed() {
    return tagUsed;
  }

  public Alliance getAlliance() {
    return alliance;
  }

  public double getFrameAgeMs() {
    return frameAgeMs;
  }

  public void setAlliance(Alliance newAlliance) {
    if (newAlliance == alliance) {
      return;
    }
    alliance = newAlliance;
    resetTracking();
  }

  public void resetTracking() {
    tagVisible = false;
    tagUsed = 0;
    distanceToTarget = -1;
    fidOrder.clear();
    fidResult = null;
  }
}
