package org.firstinspires.ftc.teamcode.Libs;

import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Utility to merge Panels Dashboard virtual gamepad controls with FTC physical gamepads.
 */
public class PanelsGamepadUtil {

    public static void update(Gamepad physicalGamepad1, Gamepad physicalGamepad2) {
        try {
            if (physicalGamepad1 != null) {
                merge(physicalGamepad1, PanelsGamepad.INSTANCE.getFirstManager());
            }
            if (physicalGamepad2 != null) {
                merge(physicalGamepad2, PanelsGamepad.INSTANCE.getSecondManager());
            }
        } catch (Exception ignored) {
        }
    }

    public static void merge(Gamepad physical, GamepadManager manager) {
        if (physical == null || manager == null) return;

        if (manager.getDpadUp()) physical.dpad_up = true;
        if (manager.getDpadDown()) physical.dpad_down = true;
        if (manager.getDpadLeft()) physical.dpad_left = true;
        if (manager.getDpadRight()) physical.dpad_right = true;

        if (manager.getCross()) physical.a = true;
        if (manager.getCircle()) physical.b = true;
        if (manager.getSquare()) physical.x = true;
        if (manager.getTriangle()) physical.y = true;

        if (manager.getL1()) physical.left_bumper = true;
        if (manager.getR1()) physical.right_bumper = true;

        if (manager.getL2() > 0.05) physical.left_trigger = (float) manager.getL2();
        if (manager.getR2() > 0.05) physical.right_trigger = (float) manager.getR2();

        if (manager.getOptions()) physical.start = true;
        if (manager.getShare()) physical.back = true;
        if (manager.getPs()) physical.guide = true;

        if (manager.getLeftStick() != null) {
            if (Math.abs(manager.getLeftStick().getX()) > 0.05) {
                physical.left_stick_x = (float) manager.getLeftStick().getX();
            }
            if (Math.abs(manager.getLeftStick().getY()) > 0.05) {
                physical.left_stick_y = (float) manager.getLeftStick().getY();
            }
        }

        if (manager.getRightStick() != null) {
            if (Math.abs(manager.getRightStick().getX()) > 0.05) {
                physical.right_stick_x = (float) manager.getRightStick().getX();
            }
            if (Math.abs(manager.getRightStick().getY()) > 0.05) {
                physical.right_stick_y = (float) manager.getRightStick().getY();
            }
        }
    }
}
