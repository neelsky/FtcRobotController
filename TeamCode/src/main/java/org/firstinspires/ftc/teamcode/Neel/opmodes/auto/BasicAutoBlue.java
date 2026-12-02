package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@Autonomous(name = "Basic Auto Blue V2", group = "Glitch")
public class BasicAutoBlue extends BasicAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
