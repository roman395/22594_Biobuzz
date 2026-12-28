package org.firstinspires.ftc.teamcode.core;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class GlobalVariables {
    public static Pose lastPose = new Pose(56.34, 9.05, Math.toRadians(-90));
    private static Pose lastPoseAuto;
    private static boolean autoWas = false;

    public Pose getLastPose() {
        if (autoWas) {
            autoWas = false;
            return lastPoseAuto;
        }
        return lastPose;
    }

    public void setLastPose(Pose newPose) {
        lastPoseAuto = newPose;
        autoWas = true;
    }
    public void reset() {
        autoWas = false;
        lastPoseAuto = null;
    }
    public boolean getAutoWas(){return autoWas;}
}
