package org.firstinspires.ftc.teamcode.Neel.subsystems.robot;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.StatusLight;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.AutoAimTurret;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.Shooter;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class RobotContainer {

  public Drivetrain drivetrain;
  public AutoAimTurret turret;
  public Shooter shooter;
  public Intake intake;
  public Transfer transfer;
  public StatusLight light;

  public Follower follower;
  public Alliance alliance;

  public RobotContainer(HardwareMap hardwareMap, Alliance alliance) {
    follower = Constants.createFollower(hardwareMap);

    turret = new AutoAimTurret(hardwareMap, alliance, follower);
    this.alliance = alliance;

    drivetrain = new Drivetrain(hardwareMap, false);
    shooter = new Shooter(hardwareMap);
    transfer = new Transfer(hardwareMap);
    intake = new Intake(hardwareMap);
    light = new StatusLight(hardwareMap);
  }

  public void update() {
    turret.update();
    shooter.setDistanceInches(turret.getDistanceToTargetInches());
    shooter.update();
    light.setAimed(turret.isAimed());
    light.setFlywheelReady(shooter.atSpeed());
    light.setTagVisible(turret.isTagVisible());
    light.update();
  }
  public double getFieldHeadingRad() {

    return follower.getPose().getHeading();
  }


  public void stop() {

    shooter.stop();
    transfer.stop();
    intake.stop();
  }

  public void setPose(Pose startingPose) {
    follower.setPose(startingPose);
  }

  public void startShooting() {
    intake.start();
    transfer.forceFeed();
  }

  public void stopShooting() {
    transfer.runBackward();
  }


  public void addTelemetry(Telemetry telemetry) {
    telemetry.addData("READY TO SHOOT", !turret.isAimKnown() ? "NO - looking for the tags"
        : !turret.canReach() ? "NO - turret at its limit"
        : !turret.isAimed() ? "NO - turret turning"
        : !turret.getVision().isTagVisible() ? "NO - camera says the turret isn't there yet"
        : !shooter.atSpeed() ? "AIMED - flywheel spinning up"
        : "YES");
    turret.addTelemetry(telemetry);
    telemetry.addData("lights", light.status());
    telemetry.addData("flower intake", intake.hasFlower() ? "gamepad 2 dpad right / left" : "NOT FOUND: add a servo named flowerIntake to the config");
    shooter.addTelemetry(telemetry);
    transfer.addTelemetry(telemetry);
  }

}
