package edu.nobles.robotics.parameters;

import com.acmerobotics.dashboard.config.Config;

//Key: if not specified, is on control hub

@Config
public class DeviceNameList {

    // Motors
    public static final String vertSlideUpName = "motorExp0";
    public static final String vertSlideDownName = "motorExp1";
    public static final String horizontalSlide = "motorExp2";

    public static final String frontLeftName = "motor3";
    public static final String frontRightName = "motor1";
    public static final String backLeftName = "motor2";
    public static final String backRightName = "motor0";

    // Servos
    public static final String clawName = "servo2";
    public static final String intake1spinName = "servoExp0";
    public static final String intake1FlipName = "servo0";

    // Sensor
    public static final String color = "color";
    public static final String touch = "touch";

}
