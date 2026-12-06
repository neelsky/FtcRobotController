package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;


@Autonomous(name = "Wait and Park Red Right", group = "Glitch")
public class WaitAndParkAutoRedRight extends WaitAndParkAutoRed {

    @Override
    protected Pose parkingPose() {
        return FieldMap.RIGHT_PARKING_POSE;
    }
}