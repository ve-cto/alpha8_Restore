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

package first.robot.mechanisms;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import first.robot.util.BetterAlerts;
import first.robot.util.CANUtil;

public class SimpleFlywheel implements Mechanism {
    private CANUtil kCANUtil = CANUtil.getInstance();
    private BetterAlerts bAlerts = BetterAlerts.getInstance(); 

    private record deviceEntry(
        String name,
        TalonFX device,
        double ratio
    ) {}
    private final List<deviceEntry> devices = Collections.synchronizedList(new ArrayList<>());
    
    private final VelocityVoltage c_velocityVoltage = new VelocityVoltage(0).withSlot(0);
    private final CoastOut c_coastOut = new CoastOut();

    public SimpleFlywheel() {}
    public void periodic() {}

    public int addDevice(String name, int deviceId, CANBus bus, InvertedValue invert, double ratio) {
        int id = devices.size();
        TalonFX device = new TalonFX(deviceId, bus);
        MotorOutputConfigs config = new MotorOutputConfigs().withInverted(invert);
        device.getConfigurator().apply(config);
        deviceEntry entry = new deviceEntry(name, device, ratio);
        devices.add(entry);
        kCANUtil.registerDevice(name, deviceId, CANUtil.DeviceType.TalonFX, devices.get(id).device);
        return id;
    }
    
    private boolean exists(int id) {
        return id >= 0 && id < devices.size();
    }

    private boolean applySlot0Configs(int id, Slot0Configs config) {
        StatusCode status = devices.get(id).device.getConfigurator().apply(config);
        return status.isOK();
    }

    public boolean setGains(int id, double kP, double kI, double kD, double kS, double kV) {
        return applySlot0Configs(id, new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKV(kV).withKS(kS));
    }

    private boolean setVelocity(AngularVelocity vel) {
        synchronized (devices) {
            for (deviceEntry device : devices) {
                StatusCode status = device.device.setControl(c_velocityVoltage.withVelocity(vel.times(device.ratio)));
                if (status.isError()) {
                    // TODO: handle errors
                }
            }
        }
        return true;
    }
    
    private boolean stopMotors() {
        synchronized (devices) {
            for (deviceEntry device : devices) {
                StatusCode status = device.device.setControl(c_coastOut);
                if (status.isError()) {
                    // TODO: handle errors
                }
            }
        }
        return true;
    }

    // public AngularVelocity getVelocity(int id) {
    //     return devices.get(id).device.getVelocity().getValue();
    // }
    public AngularVelocity getMotorVelocity() {
        return devices.get(0).device.getVelocity().getValue();
    }
    public AngularVelocity getMechanismVelocity() {
        return devices.get(0).device.getVelocity().getValue().div(devices.get(0).ratio);
    }

    public Command setMechanismVelocity(Supplier<AngularVelocity> velocity) {
        return run(coroutine -> {
            while (true) {
                setVelocity(velocity.get());
                coroutine.yield();
            }
        }).named("SimpleFlywheel.setMechanismVelocity");
    }
    public Command coast() {
        return run(coroutine -> {
            while (true) {
                stopMotors();
                coroutine.yield();
            }
        }).named("SimpleFlywheel.coast");
    }
}
