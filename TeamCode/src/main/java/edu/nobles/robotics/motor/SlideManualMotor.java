package edu.nobles.robotics.motor;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.Motor.ZeroPowerBehavior;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.ANewActionTeleOpMode;

import java.util.function.Supplier;

import edu.nobles.robotics.ActionEx;

public class SlideManualMotor {
    public static double ignoreCutoff = 0.05;

    enum Mode {UpOnly, DownOnly, UpDown}

    private final MotorEx slideUpMotor;
    private final MotorEx slideDownMotor;
    private final Telemetry telemetry;

    Mode mode = Mode.UpOnly;
    ZeroPowerBehavior zeroPowerBehavior;


    public SlideManualMotor(MotorEx slideUpMotor, MotorEx slideDownMotor, Telemetry telemetry) {
        this.slideUpMotor = slideUpMotor;
        this.slideDownMotor = slideDownMotor;
        this.telemetry = telemetry;
    }

    void setUpPower(double power) {
        if (slideUpMotor != null && (mode == Mode.UpDown || mode == Mode.UpOnly)) {
            power *= ANewActionTeleOpMode.vertUp_maxPower;
            slideUpMotor.set(power);
        }
    }

    void setDownPower(double power) {
        if (slideDownMotor != null && (mode == Mode.UpDown || mode == Mode.DownOnly)) {
            power *= ANewActionTeleOpMode.vertDown_maxPower;
            slideDownMotor.set(power);
        }
    }

    public void setPower(double power) {
        if (Math.abs(power) < ignoreCutoff) {
            setUpPower(0);
            setDownPower(0);
            setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        } else if (power > 0) {
            setZeroPowerBehavior(ZeroPowerBehavior.FLOAT);
            setUpPower(power);
            setDownPower(power * ANewActionTeleOpMode.vertUp_PowerFactor);
        } else {
            setZeroPowerBehavior(ZeroPowerBehavior.FLOAT);
            setUpPower(power);
            setDownPower(power * ANewActionTeleOpMode.vertDown_PowerFactor);
        }
    }

    private void setZeroPowerBehavior(ZeroPowerBehavior target) {
        if (zeroPowerBehavior != target) {
            zeroPowerBehavior = target;
            if (slideUpMotor != null)
                slideUpMotor.setZeroPowerBehavior(target);
            if (slideDownMotor != null)
                slideDownMotor.setZeroPowerBehavior(target);
        }
    }

    void changeMode() {
        switch (mode) {
            case UpOnly:
                mode = Mode.DownOnly;
                break;
            case DownOnly:
                mode = Mode.UpDown;
                break;
            case UpDown:
                mode = Mode.UpOnly;
                break;
        }
    }

    public class SlideManualMotorWithJoystickAction implements ActionEx {
        Supplier<Float> joystickPosition;
        Supplier<Boolean> modeChange;
        boolean inited;

        public SlideManualMotorWithJoystickAction(Supplier<Float> joystickPosition, Supplier<Boolean> modeChange) {
            this.joystickPosition = joystickPosition;
            this.modeChange = modeChange;
        }

        public String getDeviceName() {
            return "SlideManualMotor";
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!inited) {
                if (slideUpMotor != null) {
                    slideUpMotor.setRunMode(Motor.RunMode.RawPower);
                    slideUpMotor.resetEncoder();
                }
                if (slideDownMotor != null) {
                    slideDownMotor.setRunMode(Motor.RunMode.RawPower);
                    slideDownMotor.resetEncoder();
                }
                inited = true;
            }

            if (modeChange.get()) {
                changeMode();
            }

            setPower(joystickPosition.get());

            telemetry.addData("VertSlide mode", mode.name());
            if (slideUpMotor != null)
                telemetry.addData("VertSlide Up position", slideUpMotor.getCurrentPosition());
            if (slideDownMotor != null)
                telemetry.addData("VertSlide Down position", slideDownMotor.getCurrentPosition());

            return true;
        }
    }

    public ActionEx runWithJoystick(Supplier<Float> joystickPosition, Supplier<Boolean> modeChange) {
        return new SlideManualMotorWithJoystickAction(joystickPosition, modeChange);
    }

}
