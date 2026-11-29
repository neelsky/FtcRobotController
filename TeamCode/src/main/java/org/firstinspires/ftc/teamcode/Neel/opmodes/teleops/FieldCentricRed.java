package org.firstinspires.ftc.teamcode.Neel.opmodes.teleops;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Neel.subsystems.Alliance;

@TeleOp(name = "FieldCentric Red", group = "Glitch")
public class FieldCentricRed extends KekoaDrive {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

}
