package org.firstinspires.ftc.teamcode.Neel.opmodes.auto.old;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.Neel.opmodes.auto.AutoBase;

public abstract class HiveAuto extends AutoBase {
  public static double WALL_X = 64.75;
  public static double START_Y = -10;
  public static double START_OFF_WALL_IN = 4;

  public static double BALLS_X = 67;
  public static double BALLS_END_Y = -62.4;
  public static double BALLS_SWEEP_IN = 15;
  public static double BALLS_BACK_OFF_IN = 4;

  public static double CHECK_X = 43.85;
  public static double CHECK_Y = -10.75;
  public static double CHECK_APPROACH_IN = 10;
  public static double REAR_SHOOT_BACK_IN = 6;

  public static double LANE_Y = -42.25;
  public static double AUDIENCE_SHOOT_X = -49.85;
  public static double AUDIENCE_SHOOT_Y = -12.75;
  public static double AUDIENCE_TURN_IN = 8;

  public static double PARK_X = -43.35;
  public static double PARK_Y = -61.25;

  public static double SHOOT_HEADING_DEG = -90;
  public static double INTAKE_MAX_POWER = 0.5;
  public static double SWEEP_TIMEOUT_S = 3.5;
  public static double INTAKE_EXTRA_S = 0.3;
  public static double FIRST_SHOOT_TIME_S = 5;
  public static double SECOND_SHOOT_TIME_S = 4;
  public static double TILT_LOOK_TIME_S = 0.8;
  public static int TAG_SEEN_READINGS = 5;
  public static double PARK_START_S = 26;

  public static boolean START_ON_LEFT_WALL = false;

  private boolean leftWall = START_ON_LEFT_WALL;

  @Override
  public void runOpMode() throws InterruptedException {
    double sh = SHOOT_HEADING_DEG;

    initRobot(onField(WALL_X, START_Y, 0));
    while (opModeInInit()) {
      boolean wasLeft = leftWall;
      if (gamepad1.dpad_left) {
        leftWall = true;
      }
      if (gamepad1.dpad_right) {
        leftWall = false;
      }
      if (leftWall != wasLeft) {
        robot.setPose(onField(WALL_X, START_Y, 0));
      }
      Pose p = robot.follower.getPose();
      telemetry.addData("START", "%s side wall, 3rd tile from your wall, intake facing the wall (away from the hive)",
          leftWall ? "LEFT" : "RIGHT");
      telemetry.addData("change side", "gamepad 1 dpad left / right");
      telemetry.addData("start pose (center = 0,0)", "%.1f, %.1f, %.0f°", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
      inInit();
    }
    if (!startMatch()) {
      return;
    }
    shootDeadlineS = PARK_START_S;

    logStep(1, "Turning to shoot");
    robot.shooter.start();
    driveTo(onField(WALL_X - START_OFF_WALL_IN, START_Y, sh));

    logStep(2, "Shooting preloads");
    aimAndShoot(FIRST_SHOOT_TIME_S);

    logStep(3, "Picking up balls");
    robot.shooter.stop();
    startIntake();
    driveTo(onField(BALLS_X, BALLS_END_Y + BALLS_SWEEP_IN, -90), 0.7);
    driveTo(onField(BALLS_X, BALLS_END_Y, -90), INTAKE_MAX_POWER, SWEEP_TIMEOUT_S);
    waitSeconds(INTAKE_EXTRA_S);
    driveTo(onField(BALLS_X - BALLS_BACK_OFF_IN, BALLS_END_Y + BALLS_SWEEP_IN, -90), 0.7);
    robot.intake.stop();

    logStep(4, "Checking which cell is up");
    robot.shooter.start();
    driveTo(onField(CHECK_X + CHECK_APPROACH_IN, CHECK_Y, sh));
    driveTo(onField(CHECK_X, CHECK_Y, sh));
    boolean rearCell = seesTags(TILT_LOOK_TIME_S, TAG_SEEN_READINGS);

    logStep(5, rearCell ? "To the rear cell" : "To the audience cell");
    if (rearCell) {
      driveTo(onField(CHECK_X + REAR_SHOOT_BACK_IN, CHECK_Y, sh));
    } else {
      driveTo(onField(CHECK_X + AUDIENCE_TURN_IN, CHECK_Y, sh));
      driveTo(onField(CHECK_X + AUDIENCE_TURN_IN, LANE_Y, sh));
      driveTo(onField(AUDIENCE_SHOOT_X, LANE_Y, sh));
      driveTo(onField(AUDIENCE_SHOOT_X, AUDIENCE_SHOOT_Y, sh));
    }

    logStep(6, "Shooting");
    aimAndShoot(SECOND_SHOOT_TIME_S);

    logStep(7, "Parking");
    robot.stop();
    if (rearCell) {
      driveTo(onField(CHECK_X + REAR_SHOOT_BACK_IN, LANE_Y, sh));
    }
    driveTo(onField(PARK_X, LANE_Y, sh));
    driveTo(onField(PARK_X, PARK_Y, sh));

    finish();
  }

  protected Pose onField(double x, double y, double headingDeg) {
    double heading = Math.toRadians(headingDeg);
    if (leftWall) {
      x = -x;
      heading = Math.PI - heading;
    }
    return new Pose(x, y, heading);
  }
}
