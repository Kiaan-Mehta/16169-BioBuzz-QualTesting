package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Alliance;

/** Blue Auto that always runs the non-modular HogRider (Routine.HOG_RIDER_FIXED), whatever the init menu's Auto type says. */
@Autonomous(name = "Blue Auto Non-Modular", preselectTeleOp = BioBuzzTeleOp.NAME)
public class BlueAutoNonModular extends BioBuzzAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected boolean alwaysNonModular() {
        return true;
    }
}
