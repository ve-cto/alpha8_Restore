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

// designed to run on a XIAO-RP2040-Plus

#include <Adafruit_TinyUSB.h>
#include <FastLED.h>
#include <SwitchMatrix.h> // SwitchMatrixLib (my libary!)

#define LED_PIN D10
#define LED_NUM 24
#define LED_TYPE WS2812B
#define LED_CORDER GRB

CRGB ledEstopStrip[LED_NUM];

DEFINE_GRADIENT_PALETTE(pDisconnected) {
    0, 255, 0, 0,     // red
    85, 0, 0, 0,   // black
    2*85, 0, 0, 0,   // black
    255, 255,   0, 0,   // red
};
DEFINE_GRADIENT_PALETTE(pDisabled) {
    0, 255, 0,   0,   // red
    43, 255, 69,   0,   // orange-red
    86, 0, 0, 0,   // black
    171, 0, 0, 0,   // black
    213, 255, 69,   0,   // orange-red
    255, 255, 0, 0,   // red
};
DEFINE_GRADIENT_PALETTE(pAutonomous) {
    0,   255,   0,   0,   // Red
    42,  255, 165,   0,   // Orange
    85,  255, 255,   0,   // Yellow
    128,   0, 255,   0,   // Green
    170,   0, 255, 255,   // Cyan
    212,   0,   0, 255,   // Blue
    235, 140,   0, 255,   // Purple
    255, 255,   0,   0    // Red 
};
DEFINE_GRADIENT_PALETTE(pTeleop) {
    0,     0,   0, 255,   // blue
    64, 128,   0, 128,   // purple
    128, 0, 0, 0,   // black
    192, 128,   0, 128,   // purple
    255,   0,   0, 255    // blue
};
DEFINE_GRADIENT_PALETTE(pEstop) {
    0,   255,   0,   0,   // red
    128, 255, 165,   0,   // orange
    255, 255,   0,   0    // red
};

CRGBPalette16 currentPalette = pDisconnected;

//  _| 26 | 27 | 28 |
// 6 | E  | 1S | 2X |
// 7 | 3O | 4T | 5L1|
// 8 | 6R1| 7L3| 8R3|
// where 6, 7 and 8 are inputs and 26, 27 and 28 are outputs

const u_int rowPins[] = {26, 27, 28};
const u_int colPins[] = {6, 7, 0};
const boolean isRowsInputs = true;
const boolean isUsingInternalPullups = true;

SwitchMatrix buttonMatrix(rowPins, colPins, 3, 3, isRowsInputs, isUsingInternalPullups);

// Keyboard HID report
uint8_t const desc_hid_kbd_report[] = {
  TUD_HID_REPORT_DESC_KEYBOARD()
};
Adafruit_USBD_HID usb_hid_kbd;

// Stuff needed for handling the estop button
volatile bool isEstopPressed = false;
volatile bool isEstopPressedRecent = false;
uint32_t lastSpacebarPressMs = 0;
uint32_t spacebarReleaseTimeMs = 0;
uint16_t spacebarPressDelayMs = 1000;
bool isSpacebarHeld = false;

// Dualshock 4 HID report descriptor
uint8_t const desc_hid_report[] = {
  0x05, 0x01,        // Usage Page (Generic Desktop Ctrls)
  0x09, 0x05,        // Usage (Game Pad)
  0xA1, 0x01,        // Collection (Application)
  0x85, 0x01,        //   Report ID (1)
  0x09, 0x30,        //   Usage (X) - Left Stick X
  0x09, 0x31,        //   Usage (Y) - Left Stick Y
  0x09, 0x32,        //   Usage (Z) - Right Stick X
  0x09, 0x35,        //   Usage (Rz) - Right Stick Y
  0x15, 0x00,        //   Logical Minimum (0)
  0x26, 0xFF, 0x00,  //   Logical Maximum (255)
  0x75, 0x08,        //   Report Size (8)
  0x95, 0x04,        //   Report Count (4)
  0x81, 0x02,        //   Input (Data,Var,Abs)
  0x09, 0x39,        //   Usage (Hat switch) - D-Pad
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x07,        //   Logical Maximum (7)
  0x35, 0x00,        //   Physical Minimum (0)
  0x46, 0x3B, 0x01,  //   Physical Maximum (315)
  0x65, 0x14,        //   Unit (System: English Rotation, Length: Centimeter)
  0x75, 0x04,        //   Report Size (4)
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x42,        //   Input (Data,Var,Abs,Null)
  0x65, 0x00,        //   Unit (None)
  0x05, 0x09,        //   Usage Page (Button)
  0x19, 0x01,        //   Usage Minimum (Button 1)
  0x29, 0x0E,        //   Usage Maximum (Button 14)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x01,        //   Logical Maximum (1)
  0x75, 0x01,        //   Report Size (1)
  0x95, 0x0E,        //   Report Count (14)
  0x81, 0x02,        //   Input (Data,Var,Abs)
  0x06, 0x00, 0xFF,  //   Usage Page (Vendor Defined 0xFF00)
  0x09, 0x20,        //   Usage (0x20)
  0x75, 0x06,        //   Report Size (6)
  0x95, 0x01,        //   Report Count (1)
  0x15, 0x00,        //   Logical Minimum (0)
  0x25, 0x7F,        //   Logical Maximum (127)
  0x81, 0x02,        //   Input (Data,Var,Abs)
  0x05, 0x01,        //   Usage Page (Generic Desktop Ctrls)
  0x09, 0x33,        //   Usage (Rx) - L2 Trigger
  0x09, 0x34,        //   Usage (Ry) - R2 Trigger
  0x15, 0x00,        //   Logical Minimum (0)
  0x26, 0xFF, 0x00,  //   Logical Maximum (255)
  0x75, 0x08,        //   Report Size (8)
  0x95, 0x02,        //   Report Count (2)
  0x81, 0x02,        //   Input (Data,Var,Abs)
  0x06, 0x00, 0xFF,  //   Usage Page (Vendor Defined 0xFF00)
  0x09, 0x21,        //   Usage (0x21)
  0x95, 0x36,        //   Report Count (54) - Remaining sensor/touchpad padding
  0x81, 0x02,        //   Input (Data,Var,Abs)

  // --- OUTPUT REPORT (Rumble & Lightbar from Host) ---
  0x85, 0x05,        //   Report ID (5)
  0x09, 0x22,        //   Usage (0x22)
  0x95, 0x1F,        //   Report Count (31)
  0x91, 0x02,        //   Output (Data,Var,Abs)

  // --- FEATURE REPORTS (Required for DS4 Handshake) ---
  0x85, 0x02,        //   Report ID (2) - Calibration
  0x09, 0x24,        //   Usage (0x24)
  0x95, 0x24,        //   Report Count (36)
  0xB1, 0x02,        //   Feature (Data,Var,Abs)
  0x85, 0xA3,        //   Report ID (163) - Firmware Info
  0x09, 0x25,        //   Usage (0x25)
  0x95, 0x30,        //   Report Count (48)
  0xB1, 0x02,        //   Feature (Data,Var,Abs)
  0xC0               // End Collection
};

typedef struct __attribute__((packed)) {
  uint8_t lx;          // Packet Byte 1 (0-255)
  uint8_t ly;          // Packet Byte 2 (0-255)
  uint8_t rx;          // Packet Byte 3 (0-255)
  uint8_t ry;          // Packet Byte 4 (0-255)
  uint8_t buttons1;    // Packet Byte 5: D-Pad (4 bits) + Square, Cross, Circle, Triangle (4 bits)
  uint8_t buttons2;    // Packet Byte 6: L1, R1, L2, R2, Share, Options, L3, R3 (8 bits)
  uint8_t buttons3;    // Packet Byte 7: PS (1 bit) + Touchpad (1 bit) + 6-bit Counter (6 bits)
  uint8_t l2_trigger;  // Packet Byte 8: L2 Analog (0-255) -> HID Usage Rx
  uint8_t r2_trigger;  // Packet Byte 9: R2 Analog (0-255) -> HID Usage Ry
  uint8_t padding[54]; // Packet Bytes 10-63
} ds4_input_report_t;

Adafruit_USBD_HID usb_hid;
ds4_input_report_t ds4_report;

volatile uint8_t rumbleL = 0;
volatile uint8_t rumbleR = 0;

// callback for catching rumble commands from host computer
void set_report_cb(uint8_t report_id, hid_report_type_t report_type, uint8_t const* buffer, uint16_t bufsize) {
  if (report_type == HID_REPORT_TYPE_OUTPUT && report_id == 0x05 && bufsize >= 5) {
    rumbleL = buffer[4];
    rumbleR = buffer[3];
  }
}

// callback for responding to feature requests, so the host computer knows we exist
uint16_t get_report_cb(uint8_t report_id, hid_report_type_t report_type, uint8_t* buffer, uint16_t reqlen) {
  if (report_type == HID_REPORT_TYPE_FEATURE) {
    if (report_id == 0x02 && reqlen >= 36) {
      memset(buffer, 0, 36);
      return 36;
    }
    if (report_id == 0xA3 && reqlen >= 48) {
      memset(buffer, 0, 48);
      return 48;
    }
  }
  return 0;
}


volatile bool b1Pressed;
volatile bool b2Pressed;
volatile bool b3Pressed;
volatile bool b4Pressed;
volatile bool b5Pressed;
volatile bool b6Pressed;
volatile bool b7Pressed;
volatile bool b8Pressed;
// volatile b9Pressed;

void buttonPressed(uint row, uint col) {
  if (row == 0) {
    if (col == 0) {
      // estop button!!
      isEstopPressed = true;
      isEstopPressedRecent = true;
    }
    if (col == 1) {
      b1Pressed = true;
    }
    if (col == 2) {
      b2Pressed = true;
    }
  }
  if (row == 1) {
    if (col == 0) {
      b3Pressed = true;
    }
    if (col == 1) {
      b4Pressed = true;
    }
    if (col == 2) {
      b5Pressed = true;
    }
  }
  if (row == 2) {
    if (col == 0) {
      b6Pressed = true;
    }
    if (col == 1) {
      b7Pressed = true;
    }
    if (col == 2) {
      b8Pressed = true;
    }
  }
}
// callback
void buttonReleased(uint row, uint col) {
  if (row == 0) {
    if (col == 0) {
      // estop button!!
      isEstopPressed = false;
    }
    if (col == 1) {
      b1Pressed = false;
    }
    if (col == 2) {
      b2Pressed = false;
    }
  }
  if (row == 1) {
    if (col == 0) {
      b3Pressed = false;
    }
    if (col == 1) {
      b4Pressed = false;
    }
    if (col == 2) {
      b5Pressed = false;
    }
  }
  if (row == 2) {
    if (col == 0) {
      b6Pressed = false;
    }
    if (col == 1) {
      b7Pressed = false;
    }
    if (col == 2) {
      b8Pressed = false;
    }
  }
}

void setup() {
  Serial.begin(115200);

  TinyUSBDevice.setID(0x054C, 0x09CC);
  TinyUSBDevice.setManufacturerDescriptor("Sony Interactive Entertainment");
  TinyUSBDevice.setProductDescriptor("Wireless Controller");

  // ps4 controller
  usb_hid.setPollInterval(1);
  usb_hid.setReportDescriptor(desc_hid_report, sizeof(desc_hid_report));
  usb_hid.setReportCallback(get_report_cb, set_report_cb);
  usb_hid.begin();

  // keyboard for estop
  usb_hid_kbd.setPollInterval(2);
  usb_hid_kbd.setReportDescriptor(desc_hid_kbd_report, sizeof(desc_hid_kbd_report));
  usb_hid_kbd.begin();

  FastLED.addLeds<LED_TYPE, LED_PIN, LED_CORDER>(ledEstopStrip, LED_NUM);
  FastLED.setBrightness(200);

  buttonMatrix.begin();
  buttonMatrix.attachGlobalPressCallbackEvent(buttonPressed);
  buttonMatrix.attachGlobalReleaseCallbackEvent(buttonReleased);


  while (!TinyUSBDevice.mounted()) {
    delay(10);
  }
}

void updateLedPatternFromRumble() {
  if (rumbleL == 0) { // no rumble, asume we are disconnected from DS
    currentPalette = pDisconnected;
  } else if (rumbleL == 1) { // connected! but estopped
    currentPalette = pEstop;
  } else if (rumbleL == 2) { // connected! but disabled
    currentPalette = pDisabled;
  } else if (rumbleL == 3) { // autonomous, and enabled!
    currentPalette = pAutonomous;
  } else if (rumbleL == 4) { // teleop, and enabled!
    currentPalette = pTeleop;
  }
  // if (rumbleR == 0) { // change brightness based on right rumble
  //   FastLED.setBrightness(32);
  // } else if (rumbleR == 1) {
  //   FastLED.setBrightness(16);
  // } else if (rumbleR == 2) {
  //   FastLED.setBrightness(8);
  // }
}

void loop() {
  uint32_t now = millis();
  buttonMatrix.poll();

  if (isEstopPressed) {
    if (isEstopPressedRecent || (now - lastSpacebarPressMs >= spacebarPressDelayMs)) {
      if (usb_hid_kbd.ready()) {
        uint8_t keycode[6] = { HID_KEY_SPACE, 0, 0, 0, 0, 0 };
        usb_hid_kbd.keyboardReport(0, 0, keycode);
        
        isEstopPressedRecent = false;
        lastSpacebarPressMs = now;
        isSpacebarHeld = true;
        spacebarReleaseTimeMs = now + 50; // hold it for 50ms
      }
    }
  }

  if (isSpacebarHeld && (int32_t)(now - spacebarReleaseTimeMs) >= 0) {
    if (usb_hid_kbd.ready()) {
      usb_hid_kbd.keyboardRelease(0);
      isSpacebarHeld = false;
    }
  }

  updateLedPatternFromRumble();

  // scroll the gradient around the ring
  static uint16_t startPos16 = 0;
  const uint16_t stepPerLed = 65536UL / LED_NUM;
  EVERY_N_MILLISECONDS(15) {
    startPos16 += 256; // scroll speed
  }
  for (int i = 0; i < LED_NUM; i++) {
    uint8_t paletteIndex = (startPos16 + (i * stepPerLed)) >> 8; // blend it clockwise
    ledEstopStrip[i] = ColorFromPalette(currentPalette, paletteIndex, 255, LINEARBLEND);
  }
  if (isEstopPressed) {
    for (int i = 0; i < 8; i++) {
      ledEstopStrip[i * (LED_NUM) / 8].setRGB(255, 255, 0);
    }
  }
  FastLED.show();
          
  if (usb_hid.ready()) {
    memset(&ds4_report, 0, sizeof(ds4_report));

    // no sticks
    ds4_report.lx = 128;
    ds4_report.ly = 128;
    ds4_report.rx = 128;
    ds4_report.ry = 128;
    // no dpad
    ds4_report.buttons1 = 0x08;
    // "full" battery
    ds4_report.padding[20] = 0x1B;

    // uint8_t buttons1;    // Packet Byte 5: D-Pad (4 bits) + Square, Cross, Circle, Triangle (4 bits)
    // uint8_t buttons2;    // Packet Byte 6: L1, R1, L2, R2, Share, Options, L3, R3 (8 bits)
    // uint8_t buttons3;    // Packet Byte 7: PS (1 bit) + Touchpad (1 bit) + 6-bit Counter (6 bits)

    //  _| 26 | 27 | 28 |
    // 6 | E  | 1S | 2X |
    // 7 | 3O | 4T | 5L1|
    // 8 | 6R1| 7L3| 8R3|

    // TODO: verify
    if (b1Pressed) ds4_report.buttons1 |= (1 << 4); // square
    if (b2Pressed) ds4_report.buttons1 |= (1 << 5); // cross
    if (b3Pressed) ds4_report.buttons1 |= (1 << 6); // circle
    if (b4Pressed) ds4_report.buttons1 |= (1 << 7); // triangle
    
    if (b5Pressed) ds4_report.buttons2 |= (1 << 0); // L1
    if (b6Pressed) ds4_report.buttons2 |= (1 << 1); // R1
    if (b7Pressed) ds4_report.buttons2 |= (1 << 6); // L3
    if (b8Pressed) ds4_report.buttons2 |= (1 << 7); // R3
    
    // if the triggers are set to some value, we also need to set the triggers' digital bit high
    if (ds4_report.l2_trigger > 0) ds4_report.buttons2 |= (1 << 2); // l2 digital bit
    if (ds4_report.r2_trigger > 0) ds4_report.buttons2 |= (1 << 3); // r2 digital bit

    // send!!!!
    usb_hid.sendReport(0x01, &ds4_report, sizeof(ds4_report));
  }

  delay(4); // 250hz rate
}

