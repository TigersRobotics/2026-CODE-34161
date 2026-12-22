package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.constants.RobotSpecs;

public class LaserSensor {
    AnalogInput sensor;
    public LaserSensor(HardwareMap hardwareMap, String name) {
        this.sensor = hardwareMap.get(AnalogInput.class, name);
    }

    public double getDistance() {
        double voltage = sensor.getVoltage();
        double maxVoltage = sensor.getMaxVoltage();
        return RobotSpecs.LASER_MAX_DIST * (voltage/maxVoltage);
    }
    public double getVoltage() {return sensor.getVoltage();}
    public double getMaxVoltage() {return sensor.getMaxVoltage();}

}
