package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.Constants;
import first.team12529.robot.mechanisms.templates.MechanismElevatorTemplate;

public class Elevator extends MechanismElevatorTemplate {
    public Elevator() {
        super("Elevator", Constants.Hardware.kElevatorEndstopId, 2, Kilograms.of(5), Inches.of(2), Meters.of(0), Meters.of(2), 8); // 1:8 gearing
        addDevice("ElevatorL", Constants.Hardware.kElevatorLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive);
        addDevice("ElevatorR", Constants.Hardware.kElevatorRId, new CANBus(CANPort.CAN_S0), InvertedValue.CounterClockwise_Positive);
        setGains(4.8, 0, 0.1, 0.3, 0.25, 0.12, 0.01);
        setMotionMagic(80, 160, 1600);
    }

    public void periodic() {
        telemetrize();
    }
}
