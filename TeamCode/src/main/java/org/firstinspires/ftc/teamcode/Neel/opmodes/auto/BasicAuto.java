package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.DEFAULT_START_POSE;
import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.PARKING_POSE;
import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.RIGHT_TARGET_SHOT_POSE;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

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


  private static final Logger log = LoggerFactory.getLogger(BasicAuto.class);

  @Override
  public void runOpMode() throws InterruptedException {
    initRobot(DEFAULT_START_POSE);

    while (opModeInInit()) {
      telemetry.addLine("START: RIGHT wall, one tile from the corner, intake facing your drive team.");
      inInit();
    }
    if (!startMatch()) {
      return;
    }

    while(opModeIsActive() && matchTimer.seconds() < MAX_AUTO_TIME_S) {
      logStep(1, "Shooting");
      aimAndShoot();
      if(checkTimeout()){
        break;
      }
      logStep(2, "Corner Pickup");
      robot.intake.start();
      if(checkTimeout()){
        break;
      }
      driveTo(FieldMap.RIGHT_CORNER_INTAKE_LINEUP_POSE);


      if(checkTimeout()){
        break;
      }
      driveTo(FieldMap.RIGHT_CORNER_POSE, 0.4);
      waitForIntake(1.0);
      if(checkTimeout()){
        break;
      }
      logStep(3, "Go back to shooting spot");
      robot.shooter.start();
      if(checkTimeout()){
        break;
      }
      driveTo(DEFAULT_START_POSE);
      if(checkTimeout()){
        break;
      }
      if(robot.turret.isTagVisible()){
        logStep(4, "Shooting");
        aimAndShoot();
        break;
      }else{
        logStep(4, "Driving to other side");
        driveTo(RIGHT_TARGET_SHOT_POSE);
        if(checkTimeout()){
          break;
        }
        logStep(5, "Shooting");
        aimAndShoot();
        break;
      }
    }
    robot.stop();
    logStep(6, "Parking");
    driveTo(FieldMap.PARKING_POSE,0);
    logStep(7, "Done");
    telemetry.addData("time elapsed", matchTimer.seconds());
    telemetry.update();
  }

}
