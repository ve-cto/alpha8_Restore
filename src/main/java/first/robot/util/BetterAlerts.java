package first.robot.util;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class BetterAlerts {
    private static final List<AlertEntry> alertEntryList = Collections.synchronizedList(new ArrayList<>());

    private static final BetterAlerts instance = new BetterAlerts();

  /*
   * Returns the BetterAlerts instance.
   * This method is prefered over creating multiple instances of the class to avoid conflicts.
   */
    public static BetterAlerts getInstance() {
        return instance;
    }

    private record AlertEntry(
        int id, 
        Alert object
    ) {};

    private int alertInvalidReferenceErrorID = -1;
    
    private BetterAlerts() {
        alertInvalidReferenceErrorID = newAlert("", Level.MEDIUM, "BetterAlerts Errors");
        setAlert(alertInvalidReferenceErrorID, false);
    }

  /*
   * Create an Alert object with Contents, Level, and a Group.
   * Returns the ID number of the new Alert object to be used in future calls when updating the Alert.
   * New Alerts are enabled by default.
   */
    public int newAlert(String contents, Alert.Level level, String group) {
        int id;
        synchronized (alertEntryList) {
            id = alertEntryList.size();
            Alert obj = new Alert(group, Integer.toString(id), contents, level);
            obj.set(true);
            AlertEntry newEntry = new AlertEntry(id, obj);
            alertEntryList.add(newEntry);
        }
        return id;
    }

  /*
   * Create an Alert object with Contents, and Level.
   * Returns the ID number of the new Alert object to be used in future calls when updating the Alert.
   * New Alerts are enabled by default.
   */
    public int newAlert(String contents, Alert.Level level) {
        return newAlert(contents, level, "Default Group");
    }

  /*
   * Create an Alert object with a Level.
   * Alert contents are empty until assigned with setAlertContents().
   * Returns the ID number of the new Alert object to be used in future calls when updating the Alert.
   * New Alerts are enabled by default.
   */
    public int newAlert(Alert.Level level) {
        return newAlert("", level, "Default Group");
    }

  /*
   * Enable or disable a specific alert.
   */
    public void setAlert(int id, boolean enabled) {
        synchronized (alertEntryList) {
            if (id >= 0 && id < alertEntryList.size()) {
                alertEntryList.get(id).object.set(enabled);
            } else {
                System.err.println("Alert ID " + id + " was referenced and is out of bounds of valid IDs.");
                setAlertContents(alertInvalidReferenceErrorID, "Alert ID " + id + " was referenced and is out of bounds of valid BetterAlerts IDs.");
            }
        }
    }

  /*
   * Set the contents of a specific Alert.
   */
    public void setAlertContents(int id, String contents) {    
        synchronized (alertEntryList) {
            if (id >= 0 && id < alertEntryList.size()) {
                alertEntryList.get(id).object.setText(contents);
            } else {
                System.err.println("Alert ID " + id + " was referenced and is out of bounds of valid IDs.");
                setAlertContents(alertInvalidReferenceErrorID, "Alert ID " + id + " was referenced and is out of bounds of valid BetterAlerts IDs.");
            }
        }
    }

  /*
   * Get the contents of a specific Alert.
   */
    public String getAlertContents(int id) {
        synchronized (alertEntryList) {
            if (id >= 0 && id < alertEntryList.size()) {
                return alertEntryList.get(id).object.getText();
            } else {
                System.err.println("Alert ID " + id + " was referenced and is out of bounds of valid IDs.");
                setAlertContents(alertInvalidReferenceErrorID, "Alert ID " + id + " was referenced and is out of bounds of valid BetterAlerts IDs.");
                return "";
            }
        }
    }

  /*
   * Get the level of a specific Alert.
   */
    public Alert.Level getAlertLevel(int id) {
        synchronized (alertEntryList) {
            if (id >= 0 && id < alertEntryList.size()) {
                return alertEntryList.get(id).object.getLevel();
            } else {
                System.err.println("Alert ID " + id + " was referenced and is out of bounds of valid IDs.");
                setAlertContents(alertInvalidReferenceErrorID, "Alert ID " + id + " was referenced and is out of bounds of valid BetterAlerts IDs.");
                return null;
            }
        }
    }

    public boolean exists(int id) {
        synchronized (alertEntryList) {
            if (id >= 0 && id < alertEntryList.size()) {
                return true;
            } else {
                return false;
            }
        }
    }
}
