package first.team12529.robot.mechanisms;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.Constants;
import first.team12529.robot.mechanisms.templates.MechanismFlywheelTemplate;

public class Shooter extends MechanismFlywheelTemplate {
    public Shooter() {
        super("Shooter", 2, 1, 0.004);
        addDevice("ShooterL", Constants.Hardware.kShooterLId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive);
        addDevice("ShooterR", Constants.Hardware.kShooterRId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive);
    }

    public void periodic() {
        telemetrize();
    }
}
