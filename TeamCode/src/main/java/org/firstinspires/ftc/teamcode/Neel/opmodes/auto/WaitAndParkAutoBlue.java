package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;


@Autonomous(name = "Wait and Park Blue", group = "Glitch")
public class WaitAndParkAutoBlue extends WaitAndParkAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
