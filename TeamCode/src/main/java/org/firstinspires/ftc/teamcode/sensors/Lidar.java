package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.zones.Point;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.RobotSpecs;
import org.firstinspires.ftc.teamcode.utils.TimedTelemetry;

import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;

public class Lidar {
    
    private static final int MAX_LIST_SIZE = 250;
    private static final double STEP_SIZE = Math.PI/64;
    private static final double STEP_DELAY_MS = STEP_SIZE/(RobotSpecs.LIDAR_SERVO_SPEED/1000);
    private static Thread lidarThread;

    private static Servo sweepServo;
    private static double servoPos = Math.toRadians(175);
    private static volatile boolean running = false;

    private static LaserSensor lowerSensor;
    public static volatile List<Point> lowerDetections = new CopyOnWriteArrayList<>();
    public static volatile List<Point> upperDetections = new CopyOnWriteArrayList<>();
    private static boolean actuallyInitialized = false;
    private static double latestDistance = 1000.0;

    public static void init(HardwareMap hardwareMap) {
        init(hardwareMap, true);
    }
    public static void init(HardwareMap hardwareMap, boolean actuallyInitialize) {
        actuallyInitialized = actuallyInitialize;
        running = false;
        servoPos = Math.PI/2;
        lowerDetections.clear();
        upperDetections.clear();

        if(actuallyInitialize) {

            sweepServo = hardwareMap.get(Servo.class, "sweeper");
            lidarThread = new Thread(Lidar::lidarThreadMethod);
            lowerSensor = new LaserSensor(hardwareMap, "lowerSensor");
        }
    }

    public static void start() {
        if(actuallyInitialized && !running) {
            running = true;
            lidarThread.start();
        }
    }

    private static void lidarThreadMethod() {
        ElapsedTime timer = new ElapsedTime();
        double minPos = RobotSpecs.LIDAR_SERVO_MIN;
        double maxPos = RobotSpecs.LIDAR_SERVO_MAX;
        double fullTravelRad = maxPos - minPos;
        int servoRotationDirection = 1;
        sweepServo.setPosition((servoPos - minPos)/fullTravelRad);

        while(running && !Thread.currentThread().isInterrupted()) {
            if(timer.milliseconds() >= STEP_DELAY_MS) {
                double latestLowerDist = lowerSensor.getDistance();
                latestDistance = latestLowerDist;
                ///Check if the thing is actually in a valid position
                if(latestLowerDist < 30) {
                    Pose2D pose = OdometryV2.getPose();
                    double x = pose.getX(DistanceUnit.INCH);
                    double y = pose.getY(DistanceUnit.INCH);
                    double heading = pose.getHeading(AngleUnit.RADIANS);

                    double trueHeading = heading + servoPos - Math.PI/2;
                    double newX = x + latestLowerDist*Math.cos(trueHeading);
                    double newY = y + latestLowerDist*Math.sin(trueHeading);

                    lowerDetections.add(new Point(newX, newY));
                } else {
                    lowerDetections.add(new Point(1000, 1000));
                }
                if(lowerDetections.size() > MAX_LIST_SIZE) {
                    lowerDetections.remove(0);
                }

                servoPos += Math.PI/64 * servoRotationDirection;
                if(servoPos >= maxPos) {
                    servoPos = maxPos;
                    servoRotationDirection = -1;
                } else if (servoPos <= minPos) {
                    servoPos = minPos;
                    servoRotationDirection = 1;
                }
                sweepServo.setPosition((servoPos - minPos) /fullTravelRad);
                timer.reset();
            }
        }
    }
    public static double getDistance() {
        return latestDistance;
    }

    public static LaserSensor laserSensor() {
        return  lowerSensor;
    }

    public static void stop() {
        actuallyInitialized = false;
        running = false;

        if(lidarThread != null) {
            lidarThread.interrupt();
            try {
                lidarThread.join(100);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
            lidarThread = null;
        }
        sweepServo = null;
        lowerSensor = null;
        lowerDetections.clear();
        upperDetections.clear();
    }

}
