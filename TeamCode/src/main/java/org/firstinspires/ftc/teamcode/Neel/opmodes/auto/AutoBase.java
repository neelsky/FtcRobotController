package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.LEFT_PARKING_POSE;
import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.RIGHT_PARKING_POSE;
import static org.firstinspires.ftc.teamcode.Neel.subsystems.old.FieldMap.wrapDegrees;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.PoseKeeper;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.RobotContainer;


/**
 * Base class of all auto opmodes.
 */
public abstract class AutoBase extends LinearOpMode {
  public static double AIM_TIMEOUT_S = 1;
  public static double FLYWHEEL_TIMEOUT_S = 3;
  public static double SHOOT_TIME_S = 3;
  public static double MAX_AUTO_TIME_S = 27;
  public static double DEFAULT_PATH_TIMEOUT_S = 4;
  public static double DEFAULT_DRIVE_MAX_POWER = 1.0;
  public static double AIM_GRACE_S = 0.3;
  public static double MAX_SPIN_UP_WAIT_S = 2;
  public static double TAG_FRESH_MS = 150;
  public static Pose autoParkPose = RIGHT_PARKING_POSE;

  protected RobotContainer robot;
  protected final ElapsedTime matchTimer = new ElapsedTime();
  protected double shootDeadlineS = MAX_AUTO_TIME_S;

  protected abstract Alliance alliance();

  public void initRobot(Pose startingPose) {
    telemetry.setMsTransmissionInterval(11);
    robot = new RobotContainer(hardwareMap, alliance());
    robot.setPose(startingPose);

  }

  public void inInit() {
    telemetry.addLine("Ready. Press START.");
    robot.update();
    telemetry.update();
  }

  public boolean startMatch() {
    if (isStopRequested() || !opModeIsActive()) {
      robot.stop();
      return false;
    }
    matchTimer.reset();
    return true;
  }

  public boolean timeLeft(double untilS) {
    return opModeIsActive() && matchTimer.seconds() < untilS;
  }

  public void waitForAim(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.turret.isAimed()) {
        break;
      }
      telemetry.addData("aiming", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
  }

  public void waitForFlywheel(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.shooter.atSpeed()) {
        break;
      }
      telemetry.addData("flywheel", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
  }

  public void waitForTag(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.turret.isTagVisible()) {
        break;
      }
      telemetry.addData("wait for tag", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
  }

  public void waitSeconds(double seconds) {
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < seconds) {
      robot.update();
      telemetry.update();
    }
  }

  public boolean seesTags(double seconds, int readingsNeeded) {
    int readings = 0;
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < seconds) {
      robot.update();
      if (robot.turret.isTagVisible() && robot.turret.getVision().isNewFrame()
          && robot.turret.getVision().getFrameAgeMs() <= TAG_FRESH_MS) {
        readings++;
      }
      telemetry.addData("tag readings", "%d (need %d)", readings, readingsNeeded);
      telemetry.update();
      if (readings >= readingsNeeded) {
        return true;
      }
    }
    return false;
  }

  public void aimAndShoot() {
    aimAndShoot(SHOOT_TIME_S);
  }

  public void aimAndShoot(double shootSeconds) {
    robot.shooter.start();
    waitForAim(AIM_TIMEOUT_S);
    waitForFlywheel(FLYWHEEL_TIMEOUT_S);
    robot.startShooting();
    robot.transfer.startFeeding();
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < shootSeconds) {
      robot.update();
      robot.transfer.runFeeder(robot.shooter, true);
      telemetry.addData("shooting", "%.1f / %.1f s", timer.seconds(), shootSeconds);
      robot.addTelemetry(telemetry);
      telemetry.update();
    }
    robot.stopShooting();
  }

  public boolean seesCell(boolean rightCell, double seconds, int readingsNeeded) {
    int readings = 0;
    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && timer.seconds() < seconds) {
      robot.update();
      if (robot.turret.getVision().isNewFrame() && robot.turret.getVision().seesCell(rightCell)) {
        readings++;
      }
      telemetry.addData("looking for the " + (rightCell ? "RIGHT" : "LEFT") + " cell", "%d / %d   tags seen: %s",
          readings, readingsNeeded, robot.turret.getVision().visibleTags());
      telemetry.update();
      if (readings >= readingsNeeded) {
        return true;
      }
    }
    return false;
  }

  public void startIntake() {
    robot.intake.start();
  }

  public void logStep(int step, String description) {
    telemetry.addData("step", "[%d] %s", step, description);
    telemetry.update();
  }

  public void driveTo(Pose target) {
    driveTo(target, DEFAULT_DRIVE_MAX_POWER, DEFAULT_PATH_TIMEOUT_S);
  }

  public void driveTo(Pose target, double maxPower) {
    driveTo(target, maxPower, DEFAULT_PATH_TIMEOUT_S);
  }

  public void driveTo(Pose target, double maxPower, double timeoutS) {
    if (!opModeIsActive()) {
      return;
    }
    robot.follower.updatePose();
    Pose from = robot.follower.getPose();
    double endHeading = from.getHeading()
        + Math.toRadians(wrapDegrees(Math.toDegrees(target.getHeading() - from.getHeading())));
    target = new Pose(target.getX(), target.getY(), endHeading);
    PathChain path = robot.follower.pathBuilder()
        .addPath(new BezierLine(from, target))
        .setLinearHeadingInterpolation(from.getHeading(), target.getHeading())
        .build();
    robot.follower.followPath(path, maxPower, true);

    ElapsedTime timer = new ElapsedTime();
    while (opModeIsActive() && robot.follower.isBusy() && timer.seconds() < timeoutS) {
      robot.follower.update();
      robot.update();
      PoseKeeper.save(robot.follower.getPose(), alliance());

      Pose p = robot.follower.getPose();
      telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
      telemetry.update();
    }
    robot.follower.breakFollowing();
    robot.drivetrain.stop();
  }

  public void finish() {
    robot.follower.breakFollowing();
    robot.drivetrain.stop();
    robot.stop();
    logStep(99, "Done");
  }

  public boolean checkTimeout(){
    return matchTimer.seconds() >= MAX_AUTO_TIME_S;
  }

  public Pose checkParking(){
    if(gamepad1.dpad_left){
      autoParkPose = LEFT_PARKING_POSE;
      telemetry.addLine("Left confirmed");
    } else if (gamepad1.dpad_right) {
      autoParkPose = RIGHT_PARKING_POSE;
      telemetry.addLine("Right confirmed");
    }
    return autoParkPose;
  }

  public void parkingTelemetry(){
    telemetry.addLine("Select Parking:");
    telemetry.addLine("dpad left = left Park");
    telemetry.addLine("dpad right = right Park");
    checkParking();

  }

}
