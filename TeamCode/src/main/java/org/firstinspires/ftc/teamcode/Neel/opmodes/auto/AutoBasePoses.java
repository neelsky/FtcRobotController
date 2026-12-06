package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class AutoBasePoses {

  public static final Pose DEFAULT_START_POSE = new Pose(60.75, -36.75, -AngleUnit.Pif/2);
  public static final Pose WAIT_START_POSE = new Pose(-60.75, -36.4, -AngleUnit.Pif/2);

  public static final Pose PARKING_AUTO_START_POSE = new Pose(-60.75, -56.4, -AngleUnit.Pif/2);
  public static final Pose RIGHT_CORNER_INTAKE_LINEUP_POSE = new Pose(38.75, -62, 0);
  public static final Pose RIGHT_TARGET_SHOT_POSE = new Pose(-60.75, -36.75, AngleUnit.Pif);




  public static final Pose PARKING_POSE = new Pose(-46, -56.4, -AngleUnit.Pif/2);

  public static final Pose PARKING_LINEUP_POSE = new Pose(-52.75, -36.4, -AngleUnit.Pif/2);

}
