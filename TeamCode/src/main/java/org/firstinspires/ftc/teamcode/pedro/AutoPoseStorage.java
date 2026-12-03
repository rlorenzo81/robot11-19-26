
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

public class AutoPoseStorage {

    // Stores the final measured autonomous position.
    private static Pose savedPose = null;

    // Save the robot's measured X, Y, and heading.
    public static void save(Pose pose) {
        if (pose != null
                && Double.isFinite(pose.x())
                && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading())) {

            savedPose = new Pose(
                    pose.x(),
                    pose.y(),
                    pose.heading()
            );
        }
    }

    // Retrieve the saved autonomous position.
    public static Pose getPose() {
        return savedPose;
    }

    // Check whether a valid pose has been saved.
    public static boolean hasPose() {
        return savedPose != null;
    }

    // Clear the previously saved position.
    public static void clear() {
        savedPose = null;
    }
}
