package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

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

  protected RobotContainer robot;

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

  public void waitForAim(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while(opModeIsActive() &&  timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.turret.isAimed()) {
        break;
      }
      telemetry.addData("aiming", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
    telemetry.addData("aiming", "READY");
    telemetry.update();
  }
  public void waitForFlywheel(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while(opModeIsActive() &&  timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.shooter.atSpeed()) {
        break;
      }
      telemetry.addData("flywheel", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
    telemetry.addData("flywheel", "READY");
    telemetry.update();
  }
  public void waitForTag(double timeoutInSec) {
    ElapsedTime timer = new ElapsedTime();
    while(opModeIsActive() &&  timer.seconds() < timeoutInSec) {
      robot.update();
      if (robot.turret.isTagVisible()) {
        break;
      }
      telemetry.addData("wait for tag", "waited %.1f sec", timer.seconds());
      telemetry.update();
    }
    telemetry.addData("wait for tag", "FOUND");
    telemetry.update();
  }
  public void aimAndShoot() {
    robot.shooter.start();
    waitForAim(AIM_TIMEOUT_S);
    waitForFlywheel(FLYWHEEL_TIMEOUT_S);
    robot.startShooting();
    sleep((long)(SHOOT_TIME_S*1000));
    robot.stopShooting();
  }

  public void logStep(int step, String description) {
    telemetry.addData("step", "[%d] %s", step, description);
    telemetry.update();
  }

  public void driveTo(Pose target) {
    driveTo(target, DEFAULT_DRIVE_MAX_POWER, DEFAULT_PATH_TIMEOUT_S);
  }

  public void driveTo(Pose target, double maxPower, double timeoutS) {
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
      robot.update();
      PoseKeeper.save(robot.follower.getPose(), alliance());

      Pose p = robot.follower.getPose();
      telemetry.addData("pose", "x %.1f  y %.1f  h %.1f°", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
      telemetry.update();
    }
    robot.follower.breakFollowing();
    robot.drivetrain.stop();
  }
}
