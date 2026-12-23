package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meter;
import static org.wpilib.units.Units.Meters;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.mechanisms.templates.MechanismArmTemplate;

public class Arm extends MechanismArmTemplate {
    public Arm() {
        super("Arm", 5, 1, 0.001, 5, Meters.of(0.5), Degrees.of(-45), Degrees.of(45));
        addDevice("ArmMotor", 50, new CANBus(CANPort.CAN_S0), InvertedValue.CounterClockwise_Positive);
        setMotionMagic(80, 160, 1600);
        // setGains(1, 0, 0, 0, 0, 0, 0);
    }

    public void periodic() {
        telemetrize();
    }
}
