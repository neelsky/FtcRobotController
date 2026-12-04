package org.firstinspires.ftc.teamcode.Neel.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@Disabled
@Autonomous(name = "Basic Auto Red", group = "Glitch")
public class BasicAutoRed extends BasicAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
