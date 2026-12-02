package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.DEFAULT_START_POSE;
import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.LEFT_TARGET_SHOT_POSE;

import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;
import org.firstinspires.ftc.teamcode.Neel.subsystems.robot.turret.LimelightVision;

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

  @Override
  public void runOpMode() throws InterruptedException {
    initRobot(DEFAULT_START_POSE);



    while (opModeInInit()) {
      parkingTelemetry();
      telemetry.addLine("START: RIGHT wall, one tile from the corner, intake facing your drive team.");
      inInit();

    }
    if (!startMatch()) {
      return;
    }

    while(opModeIsActive()) {
      logStep(1, "Shooting");
      robot.intake.start();
      aimAndShoot();

      logStep(2, "Corner Pickup");
      driveTo(FieldMap.RIGHT_CORNER_INTAKE_LINEUP_POSE);
      driveTo(FieldMap.RIGHT_CORNER_INTAKE_END_POSE, 0.4);
      sleep(1000);

      if(checkTimeout()){
        break;
      }
      driveTo(DEFAULT_START_POSE);
      robot.shooter.start();
      sleep(1000);
      if(robot.turret.isTagVisible()){
        logStep(3, "Right still up, go to right shot spot");
        driveTo(DEFAULT_START_POSE);
      } else {
        logStep(3, "Right not up, go to left shot spot");
        driveTo(LEFT_TARGET_SHOT_POSE);
        sleep(1000);
      }
      if(checkTimeout()){
        break;
      }
      logStep(4, "Shooting");
      aimAndShoot();
      break;
    }
    robot.stop();
    logStep(5, "Parking");
    driveTo(FieldMap.THIS_AUTO_PARKING_POSE,0);
    logStep(6, "Done");
    telemetry.addData("time elapsed", matchTimer.seconds());
    telemetry.update();
  }

}
