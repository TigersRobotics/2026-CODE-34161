## Introduction
This is the code (work in progress) of Team 34161 in the First Tech Challenge (FTC).
Contains code from the public FTC SDK for the BIOBUZZ (2026-2027) competition, which will be replaced with our own as the season continues. 

This is the code for team 34161


## **Quick Start:**

### **OpModes:** 
These are the operation modes of the robot and can be named anything
TeleOp means it is driven by a human player during the match
Autonomous means it is an autonomous mode requiring no human input - It could still read inputs from the controller though
Autonomous modes automatically turn off after 30 seconds unless disabled in the driver hub

### **Creating OpModes:** \
Create a Java file anywhere(within the teamcode folder), but we would recommend making it in the opmodes/auto folder
To create an opmode your file must do 2 things:
Extend either OpMode or LinearOpMode and override the methods
And have @Autonomous or @TeleOp at the top to signify to the driver hub it exists

### **OpMode Vs LinearOpMode**
The OpMode methods that you **MUST** override are:
1. init\
This is the method that runs one time when you initialize the robot. 
2. loop\
this method automatically loops whenever possible

There are some methods that are optional to override:
1. stop\
This method runs when you stop the opmode - however if it takes longer than 2 seconds to run, it crashes
2. initLoop\
This method runs much like the loop one, but it only runs while the opmode is initialized and not running

There is only one method you must override in LinearOpMode: 
1. runOpMode

This runs as soon as you initialize, and only one time. There are no other methods to override.\
It is recommended to use a while loop to keep it running.\
LinearOpMode has some helpful methods/booleans including waitForStart(), opModeIsActive and sleep(read its documentation for mor info)

## **Controllers**

### **Requirements**
Our team uses custom RobotControllers for the robot to make reading and coding easier
There are some requirements that each controller should meet: 
1. Entire class being static
2. Init function - and takes hardwareMap thing; can be overloaded
3. Update function - must have an update method where there are no arguments, however more can be added with arguments
4. Stop function - Must stop all process, reset all motors and uninitialize everything
It is recommended to make as many variables as possible private 

## Example: 
```java
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class FlywheelController {
    private static DcMotorEx flywheelMotor;

    public static void init(HardwareMap hardwareMap) {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel"); ///Can use the name from the hardwareNames file too
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
    }
    public static void init(HardwareMap hardwareMap, double initialVelocity) {///An overloaded method to allow for instantly setting a velocity
        ///Would not recommend using this because it can result in penalties(starting robot too early since a motor starts in the init)
        init(hardwareMap);
        flywheelMotor.setVelocity(initialVelocity);
    }
    public static void update() {
        ///This is just to have because its a requirement
    }
    public static void update(double newFlywheelVel) {
        flywheelMotor.setVelocity(newFlywheelVel);
    }
    public static void stop() { ///Stops the motor and sets motor to null
        flywheelMotor.setPower(0);
        flywheelMotor = null; 
    }
}
```
Here, static methods are used to make sure the methods are accessible from any file.
Make sure to make the variables static too


## Credits
MarrowWeaver by SkeletonArmy - We modified and used some of their library\
PedroPathing - Using PedroPathing for our autonomous
