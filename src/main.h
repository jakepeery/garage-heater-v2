#include <Arduino.h>
#include <Preferences.h>

#include "LittleFS.h"

// time in ms to reset the encoder press button selection to the default of the
// mode selection not temp selection
// aka wait 5 seconds to go back to selecting on/off/occupied
// Replace with your network credentials

#define reset_time 5000

// Safety limits are in lib/core/src/heater_control.h

// relay pins - GPO
#define GAS_RELAY 18
#define FAN_RELAY 19
#define EXHAUST_RELAY 23

// encoder pins - GPI
#define PRESS 25
#define UP 32
#define DOWN 33

// OLED Piuns
#define OLED_SCL 22
#define OLED_SDA 21

struct Temps {
  float ON_BOARD_TEMP;    // DS18B20 #1 - on board sensor
  float IN_ROOM_TEMP;     // DS18B20 #2 - in room sensor
  float LOWER_VENT_TEMP;  // Thermocouple - lower vent exhaust temp
  bool SENSORS_VALID = false;          // false until the first complete set
  bool HAVE_READINGS = false;          // a complete set has arrived since boot
  unsigned long LAST_GOOD_TIME = 0;    // when all three last read correctly
  unsigned long LAST_CHANGE_TIME = 0;
  bool STUCK = false;                  // no reading has changed for a long time

  // False after several bad readings in a row
  bool ON_BOARD_TEMP_OK = false;
  bool IN_ROOM_TEMP_OK = false;
  bool LOWER_VENT_TEMP_OK = false;

  // Individual sensor status - true if connected and working
  bool ON_BOARD_TEMP_CONNECTED = false;
  bool IN_ROOM_TEMP_CONNECTED = false;
  bool LOWER_VENT_TEMP_CONNECTED = false;

  // Fan failure detection
  bool FAN_FAILURE_DETECTED = false;
};

// Closes the gas, then restarts from the main loop. A web handler must not restart the board
// itself: its reply is only sent after the handler returns.
void RequestRestart();

struct UserSettableData {
  Temps SENSOR_TEMPS;
  char IPAddress[64];
  char WifiMode[64];
  char SYSTEM_STATUS[128] = "Initializing...";
  bool GAS_ON = false;
  bool FAN_ON = false;
  bool EXHAUST_ON = false;
  float LOW_TEMP_SET;   // initialize value from parameter memory
  float HIGH_TEMP_SET;  // initialize value from parameter memory
  int SELECTED_MODE;
  // 1=Unoccupied  2=Heater On  3=Full Off  4=Exhaust Fan  5=Fan and Exhaust On
};
