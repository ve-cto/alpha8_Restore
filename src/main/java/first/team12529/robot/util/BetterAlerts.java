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

package first.team12529.robot.util;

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
    

    public void periodic() {}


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
    * Create an Alert object with Contents
    * Alert level defaults to HIGH. 
    * Returns the ID number of the new Alert object to be used in future calls when updating the Alert.
    * New Alerts are enabled by default.
    */
    public int newAlert(String contents) {
        return newAlert(contents, Level.HIGH, "Default Group");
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
