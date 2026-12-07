package org.firstinspires.ftc.teamcode.pedro;

import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

public interface ZoneEx {
    Point getPosition();

    boolean contains(Point point);

    boolean isInside(ZoneEx zone);

    boolean isFullyInside(ZoneEx zone);

    double distanceTo(Point point);

    double distanceTo(ZoneEx zone);

    double distanceToBoundary(Point point);

    void moveBy(double deltaX, double deltaY);

    void setPosition(double posX, double posY);

    Point[] getCorners();

    Zone toZone();
    Point getClosestPoint(Point point);
}
