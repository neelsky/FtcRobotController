package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import static org.firstinspires.ftc.teamcode.Neel.opmodes.auto.AutoBasePoses.PARKING_LINEUP_POSE;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;

/**
 * A basic auto. Use this as template for new autos.
 *
 * starting at one tilt away from the cornor with pollent, intake facing pollent.
 * 1. shoot reload balls
 * 2. go to corner to pickup
 * 3. back to starting point
 * 4. shoot
 * 5. park
 */
public abstract class WaitAndParkAuto extends AutoBase {

  private final ElapsedTime matchTimer = new ElapsedTime();

  @Override
  public void runOpMode() throws InterruptedException {
    initRobot(FieldMap.WAIT_START_POSE);

    while (opModeInInit()) {

      inInit();

    }
    if (isStopRequested()) {
      robot.stop();
      return;
    }
    matchTimer.reset();

    while(opModeIsActive() && matchTimer.seconds() < MAX_AUTO_TIME_S) {
      logStep(1, "Wait for tag");
      waitForTag(20);
      logStep(2, "Shooting");
      aimAndShoot();
    }
    logStep(5, "Parking Lineup");
    driveTo(PARKING_LINEUP_POSE);
    logStep(6, "Parking");
    driveTo(parkingPose());
    logStep(7, "Done");
    telemetry.addData("time elasped", matchTimer.seconds());
    telemetry.update();
  }

}
