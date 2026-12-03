package org.firstinspires.ftc.teamcode.turrettracking;

// Keeps the turret's original forward-facing encoder reference
// while the Robot Controller app remains running.
public class TurretZeroStorage {

    private static Integer savedCenterTicks = null;

    public static void save(int ticks) {
        savedCenterTicks = ticks;
    }

    public static boolean hasSavedZero() {
        return savedCenterTicks != null;
    }

    public static int getSavedZero() {
        if (savedCenterTicks == null) {
            throw new IllegalStateException("No autonomous turret encoder zero saved");
        }
        return savedCenterTicks;
    }

    public static void clear() {
        savedCenterTicks = null;
    }
}
