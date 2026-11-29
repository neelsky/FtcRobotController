package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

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
public abstract class BasicAuto extends AutoBase {

  private final ElapsedTime matchTimer = new ElapsedTime();

  @Override
  public void runOpMode() throws InterruptedException {
    initRobot(FieldMap.DEFAULT_START_POSE);

    while (opModeInInit()) {
      inInit();
    }
    if (isStopRequested()) {
      robot.stop();
    }
    matchTimer.reset();

    while(matchTimer.seconds() < MAX_AUTO_TIME_S) {
      robot.intake.start();
      logStep(1, "Shooting");
      aimAndShoot();
      logStep(2, "Corner Pickup");
      driveTo(FieldMap.RIGHT_CORNER_POSE);
      logStep(3, "Go back to shooting spot");
      robot.shooter.start();
      driveTo(FieldMap.DEFAULT_START_POSE);
      logStep(4, "Shooting");
      aimAndShoot();
    }
    logStep(5, "Parking");
//      driveTo(FieldMap.PARKING_POSE);
    logStep(6, "Done");
    telemetry.addData("time elasped", matchTimer.seconds());
    telemetry.update();
  }

}
