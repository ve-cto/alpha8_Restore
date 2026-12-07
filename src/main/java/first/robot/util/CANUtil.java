package first.robot.util;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;

public class CANUtil implements Mechanism {
    private BetterAlerts bAlerts = BetterAlerts.getInstance();
    private boolean disconnectSimulated = false;
    private boolean magnetSimualted = false;
    
    public static enum DeviceType {
        TalonFX,
        VictorSPX,
        CANcoder,
        Pigeon,
        SparkMax
    }

    private record CANDeviceEntry(
        String name,
        int canId,
        DeviceType type,
        Object device,
        ArrayList<Integer> alertList,
        ArrayList<Boolean> faultList
    ) {}

    private Timer refreshTimer = new Timer();

    private static final List<CANDeviceEntry> devices = Collections.synchronizedList(new ArrayList<>());

    private static final CANUtil instance = new CANUtil();
    public static CANUtil getInstance() { 
        return instance;
    }

    public CANUtil() {
        refreshTimer.start();
    }

    public void periodic() {
        if (refreshTimer.hasElapsed(Seconds.of(0.5))) {
            synchronized (devices) {
                for (CANDeviceEntry entry : devices) {
                    getDisconnected(entry);
                    getMagnetPositioning(entry);
                }
            }
            refreshTimer.reset();
        }
    }

    public void registerDevice(String deviceName, int deviceId, DeviceType deviceType, Object device) {
        CANDeviceEntry entry = new CANDeviceEntry(deviceName, deviceId, deviceType, device, new ArrayList<Integer>(), new ArrayList<Boolean>());
        entry.alertList.add(-1); // Load each entry with 4 alerts
        entry.alertList.add(-1);
        entry.alertList.add(-1);
        entry.alertList.add(-1);
        entry.faultList.add(false); // Load with four faults
        entry.faultList.add(false);
        entry.faultList.add(false);
        entry.faultList.add(false);
        devices.add(entry);
        System.out.println(String.format("Device %s with ID %s of type %s has been successfully registered to CANUtil", deviceName, deviceId, deviceType));
    }

    private void getDisconnected(CANDeviceEntry entry) {
        switch (entry.type) {
        case TalonFX:
            TalonFX fx = (TalonFX) entry.device();
            if (!fx.isConnected() || disconnectSimulated) {
                updateEntryAlert(entry, 0, true, String.format("Device '%s' (ID %s) is disconnected from the CAN bus. Timestamp: %s", entry.name, entry.canId, Timer.getMonotonicTimestamp()));
                entry.faultList.set(0, true);
                updateEntryAlert(entry, 1, false, "", Alert.Level.MEDIUM);
            } else {
                updateEntryAlert(entry, 0, false, "");
                if (entry.faultList.get(0)) {
                    updateEntryAlert(entry, 1, true, String.format("Device '%s' (ID %s) was previously disconnected from the CAN bus.", entry.name, entry.canId, Alert.Level.MEDIUM));
                }
            }
            break;
        case VictorSPX:
            // WPI_VictorSPX spx = (WPI_VictorSPX) entry.device();
            // spx.getFaults(spxfaults);
            // // if (spx.getBusVoltage() == 0 || Double.isNaN(spx.getBusVoltage()) || spxfaults.APIError || spx == null || spxfaults == null || !spx.isAlive()) {
            // if (!spx.isAlive()) {
            //     // updateDisconnectAlert(entry, true);
            // } else {
            //     // updateDisconnectAlert(entry, false);
            // }
            break;
        case CANcoder:
            CANcoder cc = (CANcoder) entry.device();
            if (!cc.isConnected() || disconnectSimulated) {
                updateEntryAlert(entry, 0, true, String.format("Device '%s' (ID %s) is disconnected from the CAN bus. Timestamp: %s", entry.name, entry.canId, Timer.getMonotonicTimestamp()));
                entry.faultList.set(0, true);
                updateEntryAlert(entry, 1, false, "", Alert.Level.MEDIUM);
            } else {
                updateEntryAlert(entry, 0, false, "");
                if (entry.faultList.get(0)) {
                    updateEntryAlert(entry, 1, true, String.format("Device '%s' (ID %s) was previously disconnected from the CAN bus.", entry.name, entry.canId, Alert.Level.MEDIUM));
                }
            }
            break;
        case Pigeon:
            Pigeon2 pig = (Pigeon2) entry.device();
            if (!pig.isConnected() || disconnectSimulated) {
                updateEntryAlert(entry, 0, true, String.format("Device '%s' (ID %s) is disconnected from the CAN bus. Timestamp: %s", entry.name, entry.canId, Timer.getMonotonicTimestamp()));
                entry.faultList.set(0, true);
                updateEntryAlert(entry, 1, false, "", Alert.Level.MEDIUM);
            } else {
                updateEntryAlert(entry, 0, false, "");
                if (entry.faultList.get(0)) {
                    updateEntryAlert(entry, 1, true, String.format("Device '%s' (ID %s) was previously disconnected from the CAN bus.", entry.name, entry.canId, Alert.Level.MEDIUM));
                }
            }
            break;
        case SparkMax:
            break;
        }
    }

    private void getMagnetPositioning(CANDeviceEntry entry) {
        if (entry.type == DeviceType.CANcoder) {
            CANcoder cc = (CANcoder) entry.device();
            if (cc.getFault_BadMagnet(false).getValue() || magnetSimualted) {
                updateEntryAlert(entry, 2, true, String.format("Device '%s' (ID %s) has reported improper magnet positioning. Timestamp: %s", entry.name, entry.canId, Timer.getMonotonicTimestamp()), Alert.Level.HIGH);
                updateEntryAlert(entry, 3, false, "", Alert.Level.MEDIUM);
                entry.faultList.set(1, true);
            } else {
                updateEntryAlert(entry, 2, false, "");
                if (entry.faultList.get(1)) {
                    updateEntryAlert(entry, 3, true, String.format("Device '%s' (ID %s) has previously reported improper magnet positioning.", entry.name, entry.canId), Alert.Level.MEDIUM);    
                }
            }
        }
    }

    private void updateEntryAlert(CANDeviceEntry entry, int id, boolean enabled, String contents) {
        if (bAlerts.exists(entry.alertList.get(id))) {
            bAlerts.setAlertContents(entry.alertList.get(id), contents);
            bAlerts.setAlert(entry.alertList.get(id), enabled);
        } else {
            entry.alertList.set(id, bAlerts.newAlert(contents, Alert.Level.HIGH, "CAN Alerts"));
        }
    }
    private void updateEntryAlert(CANDeviceEntry entry, int id, boolean enabled, String contents, Alert.Level level) {
        if (bAlerts.exists(entry.alertList.get(id))) {
            bAlerts.setAlertContents(entry.alertList.get(id), contents);
            bAlerts.setAlert(entry.alertList.get(id), enabled);
        } else {
            entry.alertList.set(id, bAlerts.newAlert(contents, level, "CAN Alerts"));
        }
    }

    public Command simulateDisconnectError(BooleanSupplier b) {
        return run(coroutine -> {
            this.disconnectSimulated = b.getAsBoolean();
        }).named("CANUtil.simulateDisconnectErrors");
    }

    public Command simulateMagenetPositioningError(BooleanSupplier b) {
        return run(coroutine -> {
            this.magnetSimualted = b.getAsBoolean();
        }).named("CANUtil.simulateMagentPositioningError");
    }
}
