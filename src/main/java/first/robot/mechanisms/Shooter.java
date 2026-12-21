package first.robot.mechanisms;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.Constants;
import first.robot.mechanisms.templates.MechanismFlywheelTemplate;

public class Shooter extends MechanismFlywheelTemplate {
    public Shooter() {
        super("Shooter");
        addDevice("ShooterL", Constants.Hardware.kShooterLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, 1, 0.004);
        addDevice("ShooterR", Constants.Hardware.kShooterRId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive, 1, 0.004);
    }

    public void periodic() {
        telemetrize();
    }
}
