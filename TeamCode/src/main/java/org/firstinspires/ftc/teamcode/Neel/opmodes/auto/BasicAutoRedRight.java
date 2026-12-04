package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;

@Autonomous(name = "Basic Auto Red Right", group = "Glitch")
public class BasicAutoRedRight extends BasicAutoRed {
    @Override
    protected Pose parkingPose() {
        return FieldMap.RIGHT_PARKING_POSE;
    }
}
