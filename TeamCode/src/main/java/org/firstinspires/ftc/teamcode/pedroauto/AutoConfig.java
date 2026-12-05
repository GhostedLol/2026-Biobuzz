package org.firstinspires.ftc.teamcode.pedroauto;

import com.acmerobotics.dashboard.config.Config;

/**
 * Settings for the camera + Pedro auto, only used by this package. Change live in FTC Dashboard
 * under Configuration > AutoConfig, then copy good values back here.
 * Positions are Pedro field inches (0 to 144), headings in degrees: 0 = +x, 90 = +y, 180 = -x.
 * A heading is the way the INTAKE faces. The shooter and camera face the opposite way.
 */
@Config
public class AutoConfig {
    // The route
    public static double START_X = 50, START_Y = 9, START_HEADING = -90; // shooter facing the hub
    public static double INTAKE_X = 8, INTAKE_Y = 8;
    public static double INTAKE_HEADING = 180; // intake facing the left wall
    public static double BACKUP_X = 14, BACKUP_Y = 8;
    public static double SHOOT_X = 58, SHOOT_Y = 135;
    public static double FIVE_X = 8, FIVE_Y = 115;
    public static double SIX_X = 9, SIX_Y = 115;
    public static double END_HEADING = 180;
    // How far the curve to the shooting spot bows from a straight line (inches), to get round the hub
    // frame. Negative = toward the left wall (away from the hub), positive = toward the hub
    public static double CURVE_RIGHT = -12;

    public static boolean INTAKE_AT_FIVE = false;
    public static long SHOOT_MS = 5000;

    // Where the hub is, only used to face roughly the right way when the camera sees no tags
    public static double HUB_X = 60, HUB_Y = 72; // red hub, estimated from the field map
    // Part of a tag cluster name to aim at ("RED", "BLUE SCORING"...), empty = any
    public static String TARGET = "RED";
    // Ignore tags that would turn the robot further than this from the hub position above
    public static double AIM_WINDOW_DEG = 45;
    public static double AIM_TOLERANCE_DEG = 2;
    public static long AIM_TIMEOUT_MS = 2000;

    // A path counts as finished this close to its end, or when its time runs out
    public static double ARRIVE_INCHES = 1.5;
    public static double ARRIVE_DEG = 4;
    public static double ARRIVE_SPEED = 4; // inches/second

    // Camera position correction
    public static boolean CAMERA_POSE = true;
    public static long LEARN_MS = 800;       // sitting still at the start while the tags are measured
    public static int LEARN_MIN_FRAMES = 5;
    public static double CAMERA_GAIN = 0.15; // share of the error fixed per camera frame
    public static double MAX_STEP = 1;       // most the pose moves per frame, inches
    public static double MAX_ERROR = 12;     // bigger disagreements are treated as bad frames
    public static double MAX_RANGE = 100;    // tags further than this are ignored
    public static double MAX_TURN_RATE = 45; // degrees/second, frames taken while turning faster are ignored
    // The hub tips, which moves its tags. A tag this far from its known height is ignored
    public static double HEIGHT_TOLERANCE = 2.5;
    // The camera looks out the shooter side, away from the intake
    public static boolean CAMERA_FACES_BACK = true;
    // The camera's left/right comes out mirrored (matches AutoAim). Check with "Pedro Camera Check"
    public static boolean MIRROR_X = true;

    // Known tag cluster positions as {field x, field y, height above the camera}, NaN = unknown.
    // Clusters seen from the start spot are measured automatically. For ones only visible elsewhere
    // (such as from the far shooting spot), measure them with "Pedro Camera Check" and paste here
    public static double[] RED_SCORING = {Double.NaN, Double.NaN, Double.NaN};
    public static double[] RED_AUDIENCE = {Double.NaN, Double.NaN, Double.NaN};
    public static double[] BLUE_AUDIENCE = {Double.NaN, Double.NaN, Double.NaN};
    public static double[] BLUE_SCORING = {Double.NaN, Double.NaN, Double.NaN};

    // Pose "Pedro Camera Check" assumes the robot is placed at
    public static double CHECK_X = 58, CHECK_Y = 135, CHECK_HEADING = 92;

    static double[] knownLandmark(String clusterName) {
        double[] landmark;
        switch (clusterName) {
            case "RED SCORING": landmark = RED_SCORING; break;
            case "RED AUDIENCE": landmark = RED_AUDIENCE; break;
            case "BLUE AUDIENCE": landmark = BLUE_AUDIENCE; break;
            case "BLUE SCORING": landmark = BLUE_SCORING; break;
            default: return null;
        }
        for (double value : landmark) {
            if (Double.isNaN(value)) return null;
        }
        return landmark;
    }
}
