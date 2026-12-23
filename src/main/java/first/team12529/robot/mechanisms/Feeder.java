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

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

import org.wpilib.hardware.bus.CANPort;

import org.wpilib.telemetry.Telemetry;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;

import first.team12529.robot.Constants;
import first.team12529.robot.mechanisms.templates.MechanismFlywheelTemplate;

public class Feeder extends MechanismFlywheelTemplate {        
    private boolean isFeeding = false;

    public Feeder() {
        super("Feeder", 1, 0.001);
        addDevice("Feeder", Constants.Hardware.kFeederSPXId, new CANBus(CANPort.CAN_S0), InvertedValue.Clockwise_Positive);    
    }

    public void periodic() {
        telemetrize();
        Telemetry.log("Feeder/isFeeding", isFeeding);
    }

    public Command feedCommand() {
        return run(coroutine -> {
            isFeeding = true;
            while (true) {
                setAllVoltage(Constants.Feeder.kFeedVoltage);
                coroutine.yield();
            }
        }).whenExited(() -> {isFeeding = false; stopMotors();}).named("Feeder.feedCommand");
    }

    public Command stop() {
        return run(coroutine -> {
            isFeeding = false;
            while (true) {
                stopMotors();
                coroutine.yield();
            }
        }).named("Feeder.stop");
    }
}
