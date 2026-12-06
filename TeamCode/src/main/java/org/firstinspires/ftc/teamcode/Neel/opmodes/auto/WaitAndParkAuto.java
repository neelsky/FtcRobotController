package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;



import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;

// Waits for an AprilTag, shoots once if detected in time, then parks
public abstract class WaitAndParkAuto extends AutoBase {

  private static final double TAG_WAIT_TIMEOUT_S = 20;

  @Override
  public void runOpMode() throws InterruptedException {
    initRobot(FieldMap.WAIT_START_POSE);

    while (opModeInInit()) {
      inInit();
    }
    if (!startMatch()) {
      return;
    }

    try {
      double shootingTimeS = AIM_TIMEOUT_S + FLYWHEEL_TIMEOUT_S + SHOOT_TIME_S;
      double latestShotStartS = MAX_AUTO_TIME_S - DEFAULT_PATH_TIMEOUT_S - shootingTimeS;

      logStep(1, "Wait for tag");
      double tagWaitS = Math.min(TAG_WAIT_TIMEOUT_S, latestShotStartS - matchTimer.seconds());
      if (seesTags(tagWaitS, 1) && timeLeft(latestShotStartS)) {
        logStep(2, "Shooting");
        aimAndShoot();
      }

      if (opModeIsActive()) {
        logStep(3, "Parking");
        driveTo(parkingPose());
      }
    } finally {
      telemetry.addData("elapsed time", matchTimer.seconds());
      finish();
    }
  }

}
