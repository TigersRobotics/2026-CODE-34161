package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.Competition;
import org.firstinspires.ftc.teamcode.constants.HardwareNames;
import org.firstinspires.ftc.teamcode.constants.RobotSpecs;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PathGenV3;
import org.firstinspires.ftc.teamcode.utils.TimedTelemetry;

public class OdometryV2 {

    private static GoBildaPinpointDriver odo;
    private static boolean setInitYet = false;
    public static void init(HardwareMap hardwareMap) {
        init(hardwareMap, true);
    }
    public static void init(HardwareMap hardwareMap, boolean initialize) {
        setInitYet = initialize;
        if(initialize) {
            if (hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.ODOMETRY_NAME) == null)
                TimedTelemetry.addLine("Test Failed", 1000);
            else TimedTelemetry.addLine("Test Passed", 1000);

            odo = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.ODOMETRY_NAME);
            odo.setOffsets(Constants.localizerConfig.xPodOffset.get(), Constants.localizerConfig.yPodOffset.get(), Constants.localizerConfig.globalDistanceUnit.get());
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            odo.setEncoderDirections(
                    Constants.localizerConfig.xPodDirection.get(),
                    Constants.localizerConfig.yPodDirection.get()
            );

            odo.resetPosAndIMU();
            TimedTelemetry.addLine("setPose reached");
        }
    }

    public static void update() {
        if(setInitYet) {
            odo.update();
            if (odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.NOT_READY) return;
            if (!setInitYet) {
                TimedTelemetry.addLine("Pose Set");
                setPose(new Pose2D(DistanceUnit.INCH, PathGenV3.tileToIN(Competition.STARTING_X_INCHES), 0, AngleUnit.DEGREES, Competition.STARTING_HEADING));
                setInitYet = true;
            }
        }
    }
    public static void stop() {
        odo = null;
        setInitYet = false;

    }


    public static double getVelX(DistanceUnit unit) {
        if(setInitYet) return odo.getVelX(unit); // per second
        return 0;
    }

    public static double getVelY(DistanceUnit unit) {
        if(setInitYet) return odo.getVelY(unit); // per second
        return 0;
    }

    public static Pose2D getPose() {
        if(setInitYet) return odo.getPosition();
        return new Pose2D(DistanceUnit.INCH, 0,0, AngleUnit.DEGREES, 0);
    }
    public static double getX(DistanceUnit unit) {
        if(setInitYet)return odo.getPosition().getX(unit);
        return 0;
    }
    public static double getY(DistanceUnit unit) {
        if(setInitYet)return odo.getPosition().getY(unit);
        return 0;
    }
    public static double getHeading(AngleUnit unit) {
        if(setInitYet) odo.getPosition().getHeading(unit);
        return 0;
    }

    public static void setHeading(double heading, AngleUnit unit) {
        if(setInitYet)odo.setHeading(heading, unit);
    }
    public static void reset() {
        if(setInitYet)odo.resetPosAndIMU();
    }

    public static void setPose(Pose2D newPose) {
        if(setInitYet)odo.setPosition(newPose);
    }

    public static GoBildaPinpointDriver.DeviceStatus getStatus() {
        if(setInitYet) return odo.getDeviceStatus();
        return GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    }

}