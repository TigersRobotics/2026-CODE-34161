package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robotControllers.MecanumDriveTrainController;
import org.firstinspires.ftc.teamcode.robotControllers.PollenTurretController;
import org.firstinspires.ftc.teamcode.robotControllers.SingleIntakeController;
import org.firstinspires.ftc.teamcode.sensors.Lidar;
import org.firstinspires.ftc.teamcode.sensors.OdometryV2;
import org.firstinspires.ftc.teamcode.utils.TimedTelemetry;
import org.firstinspires.ftc.teamcode.utils.Timer;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

public class OpModeMethods {
    public static ArrayList<Runnable> NO_PARAM_INIT = new ArrayList<>(
            List.of(
                    Timer::init
            )
    );
    public static ArrayList<Consumer<HardwareMap>> HARDWARE_MAP_INIT = new ArrayList<>(
            List.of(
                    MecanumDriveTrainController::init,
                    SingleIntakeController::init,
                    PollenTurretController::init,
                    OdometryV2::init,
                    Lidar::init
            )
    );

    public static ArrayList<Runnable> NO_PARAM_UPDATE = new ArrayList<>(
            List.of(
                    Timer::update,
                    TimedTelemetry::update,
                    OdometryV2::update
            )
    );
    // no list of parameterized methods for update, as parameters varies by number and type

    public static ArrayList<Runnable> NO_PARAM_START = new ArrayList<>(
            List.of(
                    Lidar::start
            )
    );

    public static void onTeleop(){

    }
}
