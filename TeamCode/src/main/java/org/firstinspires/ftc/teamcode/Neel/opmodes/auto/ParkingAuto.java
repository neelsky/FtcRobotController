package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;



import static org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap.LEFT_PARKING_POSE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Neel.opmodes.auto.AutoBasePoses;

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

public abstract class ParkingAuto extends AutoBase {

    @Override
    public void runOpMode() throws InterruptedException {
        initRobot(AutoBasePoses.PARKING_AUTO_START_POSE);

        while (opModeInInit()) {

            inInit();

        }
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        waitForStart();


        logStep(1, "Parking");
        driveTo(LEFT_PARKING_POSE);

        telemetry.addData("time elasped", matchTimer.seconds());
        telemetry.update();
    }

}
