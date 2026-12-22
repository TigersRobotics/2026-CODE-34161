package org.firstinspires.ftc.teamcode.opmodes;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.constants.MapSpecs;
import org.firstinspires.ftc.teamcode.marrowweaverextended.ZoneEx;
import org.firstinspires.ftc.teamcode.sensors.Colour;
import org.firstinspires.ftc.teamcode.sensors.LaserSensor;
import org.firstinspires.ftc.teamcode.sensors.Lidar;
import org.firstinspires.ftc.teamcode.sensors.OdometryV2;
import org.firstinspires.ftc.teamcode.utils.TimedTelemetry;
import org.firstinspires.ftc.teamcode.utils.Timer;

import java.util.ArrayList;
import java.util.List;

@TeleOp
public class LidarTest extends OpMode {
    final int FIELD_WIDTH = 32;
    final int FIELD_LENGTH = 32;

    LaserSensor sensor;

    @Override
    public void init() {
        Lidar.init(hardwareMap);
        TimedTelemetry.init(telemetry);
        Timer.init();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        sensor = new LaserSensor(hardwareMap, "lowerSensor");


        CameraStreamServer.getInstance().setSource(new CameraStreamSource() {
            @Override
            public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
                continuation.dispatch(bitmapConsumer -> bitmapConsumer.accept(lidarBitmap()));
            }
        });

        Lidar.start();


    }

    @Override
    public void init_loop() {

        if(gamepad1.circleWasPressed()) drawField(FIELD_LENGTH, FIELD_WIDTH);
        if(gamepad1.triangleWasPressed()) drawField(FIELD_LENGTH*2, FIELD_WIDTH*2);
        if(gamepad1.squareWasPressed()) writePoints();


        TimedTelemetry.addData("Distance: ", Lidar.getDistance());
        TimedTelemetry.addData("Voltage: ", sensor.getVoltage());
        TimedTelemetry.addData("Max Voltage: ", sensor.getMaxVoltage());
        Timer.update();
        TimedTelemetry.update();
    }

    @Override
    public void start() {
    }


    @Override
    public void loop() {
    }

    private void writePoints() {
        List<Point> detections = Lidar.lowerDetections;
        for (int i  = 0; i < detections.size(); i++) {

            TimedTelemetry.addLine(i + ", X: " + detections.get(i).getX() + ", Y: " + detections.get(i).getY(), 10000);
        }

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

        StringBuilder thing = new StringBuilder();
        for(boolean[] x : field) {
            StringBuilder line = new StringBuilder();
            for(boolean y : x) {
                if(!y) line.append("0");
                else line.append("1");
            }
            line.append("\n");

            thing.append(line);
        }

        TimedTelemetry.addLine(thing.toString(), 10000);
    }

    private Bitmap lidarBitmap() {
        Bitmap bitmap = Bitmap.createBitmap(200, 200, Bitmap.Config.ARGB_8888);
        Canvas canvas = new Canvas(bitmap);
        Paint paint = new Paint();

        List<Point> points = new ArrayList<>(Lidar.lowerDetections);
        canvas.drawColor(Color.BLACK);

        ///Draw Robot
        paint.setColor(Color.GREEN);
        canvas.drawCircle((float) OdometryV2.getX(DistanceUnit.INCH) + 50, (float) OdometryV2.getY(DistanceUnit.INCH) + 50, 4, paint);

        ///Draw Points
        for(Point point : points) {
            paint.setColor(Color.RED);
            canvas.drawCircle((float)point.getX() + 50, (float) point.getY() + 50, 2f, paint);
        }
        return bitmap;
    }
}
