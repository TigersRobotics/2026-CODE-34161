package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.constants.MapSpecs;
import org.firstinspires.ftc.teamcode.marrowweaverextended.ZoneEx;
import org.firstinspires.ftc.teamcode.sensors.Lidar;
import org.firstinspires.ftc.teamcode.sensors.OdometryV2;

@TeleOp
public class LidarTest extends OpMode {

    @Override
    public void init() {
        OdometryV2.init(hardwareMap);
        Lidar.init(hardwareMap);
    }

    @Override
    public void start() {
        Lidar.start();
    }

    @Override
    public void loop() {
        OdometryV2.update();

        if(gamepad1.circleWasPressed()) drawField(256, 256);

    }
    @Override
    public void stop() {
        OdometryV2.stop();
        Lidar.stop();
    }

    private void drawField(int length, int width) {
        boolean[][] field = new boolean[length][width];
        double xMult = 144d/length;
        double yMult = 144d/width;

        for (int x = 0; x < length; x ++) {
            for(int y = 0; y < width; y++) {
                field[x][y] = false;
                for(ZoneEx zone : MapSpecs.OBSTACLES) {
                    if(zone.contains(new Point(x*xMult, y*yMult))) {
                        field[x][y] = true;
                        break;
                    }
                }

                for(Point point : Lidar.lowerDetections) {
                    double lowerPointX = Math.floor(point.getX());
                    double lowerPointY = Math.floor(point.getY());
                    double upperPointX = Math.ceil(point.getX());
                    double upperPointY = Math.ceil(point.getY());

                    if(Math.floor(x * xMult) == lowerPointX || Math.ceil(x * xMult) == lowerPointX) {
                        if(Math.floor(y * yMult) == lowerPointY || Math.ceil(y * yMult) == lowerPointY) {
                            field[x][y] = true;
                            break;
                        }
                    }
                    if(Math.floor(x * xMult) == upperPointX || Math.ceil(x * xMult) == upperPointX) {
                        if(Math.floor(y * yMult) == upperPointY || Math.ceil(y * yMult) == upperPointY) {
                            field[x][y] = true;
                            break;
                        }
                    }

                }
            }
        }

        for(boolean[] x : field) {
            StringBuilder line = new StringBuilder();
            for(boolean y : x) {
                if(!y) line.append(" ");
                else line.append("X");
            }

            telemetry.addLine(line.toString());
            telemetry.update();
        }

    }
}
