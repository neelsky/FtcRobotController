package org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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

  private final List<Integer> tagPriority = Arrays.asList(
          32, 31, 33, 30,
          35, 36, 34, 37,
          40, 39, 41, 38,
          43, 44, 42, 45
  );
  private final Map<Integer, Integer> tagPriorityMap = new HashMap<Integer, Integer>();
  private final Map<Integer, Double> tagOffsetMap = Map.ofEntries(
          Map.entry(30, -0.17),
          Map.entry(31, -0.07),
          Map.entry(32, 0.07),
          Map.entry(33, 0.17),
          Map.entry(34, -0.17),
          Map.entry(35, -0.07),
          Map.entry(36, 0.07),
          Map.entry(37, 0.17),
          Map.entry(38, -0.17),
          Map.entry(39, -0.07),
          Map.entry(40, 0.07),
          Map.entry(41, 0.17),
          Map.entry(42, -0.17),
          Map.entry(43, -0.07),
          Map.entry(44, 0.07),
          Map.entry(45, 0.17)
  );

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
  }

  public void update() {
    // compute the angle and distance.
    LLResult result = limelight.getLatestResult();
    if (result == null || !result.isValid()) {
      this.tagVisible = false;
      return;
    }

    List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
    if (fiducials.size() == 0) {
      this.tagVisible = false;
      return;
    }
    tagVisible = true;
    fiducials.sort((a, b) -> {
        Integer rankA = tagPriorityMap.get(a.getFiducialId());
        if (rankA == null) {
          return 1;
        }
        Integer rankB = tagPriorityMap.get(a.getFiducialId());
        if (rankB == null) {
          return -1;
        }
        return Integer.compare(tagPriorityMap.get(a.getFiducialId()), tagPriorityMap.get(b.getFiducialId()));
    });
    fidOrder.clear();
    for (LLResultTypes.FiducialResult fiducial : fiducials) {
      fidOrder.add(fiducial.getFiducialId());
    }

    for (LLResultTypes.FiducialResult fiducial : fiducials) {
      if (!alliance.isHiveTag(fiducial.getFiducialId())) {
        continue;
      }
      fidResult = fiducial;
      Pose3D pose = fiducial.getTargetPoseRobotSpace();
      Double offset = this.tagOffsetMap.get(fiducial.getFiducialId());
      if (offset == null) offset = 0.0;
      double offsetAngleCoeff = Math.cos(pose.getOrientation().getYaw(AngleUnit.RADIANS));
      double x = pose.getPosition().x - offset * offsetAngleCoeff;
      double y = pose.getPosition().z;
      this.angleToTarget = -AngleUnit.DEGREES.fromRadians(Math.atan(x / y));
//      this.angleToTarget = -fiducial.getTargetXDegrees();
      this.distanceToTarget = Math.hypot(x, y);
      this.tagUsed = fiducial.getFiducialId();
      break;
    }


  }

  public void addTelemetry(Telemetry telemetry) {
    telemetry.addData("Fid Order", "%s", fidOrder.toString());


    if (fidResult == null) {
      return;
    }
    telemetry.addData("Fid target degrees", "x:%.2f, y:%.2f", fidResult.getTargetXDegrees(), fidResult.getTargetYDegrees());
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
  }
}
