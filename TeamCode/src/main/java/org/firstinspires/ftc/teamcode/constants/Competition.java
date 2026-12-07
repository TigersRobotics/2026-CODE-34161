package org.firstinspires.ftc.teamcode.constants;

import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.pedro.PolygonZoneEx;

public class Competition {


    public static final double STARTING_X_INCHES = 6;
    public static final double STARTING_Y_INCHES = 12;
    /// divide by 24 if using inches
    /// measured from the CENTER of the robot

    public static final double STARTING_HEADING = Math.toRadians(90);
    /// FROM DRIVER POV RIGHT (POINTING AT GARDEN) HEADING = 0
    public static final double STARTING_HEADING_DRIVER_OFFSET_RAD = Math.toRadians(90) - STARTING_HEADING;

//    public static final PolygonZoneEx DISABLED_SIDE = new PolygonZoneEx(
//            new Point(3, 0), new Point(3, 3),
//            new Point(6, 3), new Point(6, 0) // Change this to new Point(0, 0), new Point(0, 3)
//            // if left side needs to be disabled instead of right side
//    );

    public static final PolygonZoneEx DISABLED_SIDE = new PolygonZoneEx(
            new Point(-1,-1), new Point(-2,-2), new Point(-3,-3)
    );
//    use this if our half is free or if we want to use both sides temporarily


}
