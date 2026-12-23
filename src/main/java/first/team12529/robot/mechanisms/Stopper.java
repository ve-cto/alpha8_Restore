// MIT License
//
// Copyright (c) 2026 - FRC 12529 (Lucas Fletcher)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

package first.team12529.robot.mechanisms;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.discrete.DigitalInput;
import org.wpilib.hardware.rotation.Encoder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import first.team12529.robot.Constants;
import first.team12529.robot.util.CANUtil;

public class Stopper implements Mechanism {
    private final CANUtil kCANUtil = CANUtil.getInstance(); 
    private final TalonFX m_stopper;
    private final Encoder s_encoder = new Encoder(Constants.Hardware.kStopperEncoderAChannel, Constants.Hardware.kStopperEncoderBChannel);
    private final DigitalInput s_switch = new DigitalInput(Constants.Hardware.kStopperSwitchChannel);
    private PIDController mechanismPIDController = new PIDController(0.005, 0.001, 0.0);
    private final double kExtendedPosition = Constants.Stopper.kExtendedPosition;

    private double position = 0;
    private boolean switchTriggered = false;

    public Stopper() {
        m_stopper = new TalonFX(Constants.Hardware.kStopperId, new CANBus(CANPort.CAN_S0));
        kCANUtil.registerDevice("Stopper", Constants.Hardware.kStopperId, new CANBus(CANPort.CAN_S0), CANUtil.DeviceType.TalonFX, m_stopper);
        s_encoder.setRateWindow(50);
        
    }

    public void periodic() {
        this.position = s_encoder.getDistance();
        this.switchTriggered = s_switch.get();

        Telemetry.log("Stopper/position", position);
        Telemetry.log("Stopper/extendedSetpoint", kExtendedPosition);
        Telemetry.log("Stopper/atExtendedSetpoint", isAtSetpoint().getAsBoolean());
        Telemetry.log("Stopper/homed", getHomed());
        Telemetry.log("Stopper/switchTriggered", switchTriggered);
        Telemetry.log("Stopper/motorVelocity", m_stopper.getVelocity().getValue().in(RotationsPerSecond));
        Telemetry.log("Stopper/motorPosition", m_stopper.getPosition().getValue().in(Rotations));
        Telemetry.log("Stopper/motorVoltage", m_stopper.getMotorVoltage().getValue().in(Volts));
    }

    private void set(double speed) {
        m_stopper.setThrottle(-speed);
    }
    private void stop() {
        m_stopper.stopMotor();
    }
    private void reset() {
        s_encoder.reset();
        mechanismPIDController.reset();
    }

    private void home() {
        if (!switchTriggered) {
            this.set(0.4);
        } else {
            this.stop();
            this.reset();
        }
    }

    private void gotoExtendedPosition() {
        this.set(mechanismPIDController.calculate(this.position, kExtendedPosition));
    }

    private boolean getHomed() {
        return switchTriggered;
    }

    public Trigger isAtSetpoint() {
        return new Trigger(() -> {
            return Math.abs(kExtendedPosition - this.position) < 100;
        });
    }
    public Trigger isHomed() {
        return new Trigger(() -> getHomed());
    }

    public Command retract() {
        return run(coroutine -> {
            while (!getHomed()) {
                home();
                coroutine.yield();
            }
        }).named("Stopper.retract");
    }

    public Command extend() {
        return run(coroutine -> {
            while (isAtSetpoint().negate().getAsBoolean()) {
                gotoExtendedPosition();
                coroutine.yield();
            }
            stop();
        }).named("Stopper.extend");
    }
}
