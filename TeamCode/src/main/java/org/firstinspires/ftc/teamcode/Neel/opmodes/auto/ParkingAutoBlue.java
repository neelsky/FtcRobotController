package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;
import org.firstinspires.ftc.teamcode.Neel.subsystems.map.FieldMap;


@Autonomous(name = "Park Blue V2", group = "Glitch")
public class ParkingAutoBlue extends ParkingAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

}
