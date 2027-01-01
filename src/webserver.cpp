#include <Preferences.h>
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>

#include "ArduinoJson.h"
#include "AsyncJson.h"
#include "ESPAsyncWebServer.h"
#include "Update.h"
#include "WiFi.h"
#include "main.h"
#include "secrets.h"

#define ServerPort 80

String ssid;
String password;

bool AP_Mode;

static Preferences storedWifi;

AsyncWebServer server(ServerPort);

String get_encryption_type(wifi_auth_mode_t encryptionType) {
  switch (encryptionType) {
    case (WIFI_AUTH_OPEN):
      return "Open";
    case (WIFI_AUTH_WEP):
      return "WEP";
    case (WIFI_AUTH_WPA_PSK):
      return "WPA_PSK";
    case (WIFI_AUTH_WPA2_PSK):
      return "WPA2_PSK";
    case (WIFI_AUTH_WPA_WPA2_PSK):
      return "WPA_WPA2_PSK";
    case (WIFI_AUTH_WPA2_ENTERPRISE):
      return "WPA2_ENTERPRISE";
    case (WIFI_AUTH_MAX):
      return "WIFI_MAX";
  }
  return "Unknown";
}

String get_wifi_status(int status) {
  switch (status) {
    case WL_IDLE_STATUS:
      return "WL_IDLE_STATUS";
    case WL_SCAN_COMPLETED:
      return "WL_SCAN_COMPLETED";
    case WL_NO_SSID_AVAIL:
      return "WL_NO_SSID_AVAIL";
    case WL_CONNECT_FAILED:
      return "WL_CONNECT_FAILED";
    case WL_CONNECTION_LOST:
      return "WL_CONNECTION_LOST";
    case WL_CONNECTED:
      return "WL_CONNECTED";
    case WL_DISCONNECTED:
      return "WL_DISCONNECTED";
  }
  return "Unknown";
}

void SaveWifiInfo(String toSaveSSID, String toSavePassword) {
  Serial.println("\n\nSaving wifi info to flash");
  Serial.print("SSID: ");
  Serial.print(toSaveSSID);
  Serial.print("  Password: ");
  Serial.println(toSavePassword);

  storedWifi.begin("Wifi", false);
  storedWifi.putString("ssid", toSaveSSID);
  storedWifi.putString("password", toSavePassword);
  storedWifi.end();
}

void ScanWifi() {
  Serial.println("uPesy WiFi Scan Demo");
  Serial.println("[*] Scanning WiFi network");

  // WiFi.scanNetworks will return the number of networks found
  int n = WiFi.scanNetworks(true, true, false);
  Serial.println("[*] Scan done");
  if (n == 0) {
    Serial.println("[-] No WiFi networks found");
  } else {
    Serial.println((String) "[+] " + n + " WiFi networks found\n");
    for (int i = 0; i < n; ++i) {
      // Print SSID, RSSI and WiFi Encryption for each network found
      Serial.print(i + 1);
      Serial.print(": ");
      Serial.print(WiFi.SSID(i));
      Serial.print(" (");
      Serial.print(WiFi.RSSI(i));
      Serial.print(" dB) [");
      Serial.print(get_encryption_type(WiFi.encryptionType(i)));
      Serial.println("]");
      delay(10);
    }
  }
  Serial.println("");

  // Wait a bit before scanning again
  delay(5000);
}

// ---------------------------------------------------------------------------
// WiFi connection management
//
// States:
//   STA_CONNECTED  - joined the home network
//   STA_CONNECTING - trying to join the home network (setup AP is OFF)
//   AP_SETUP       - broadcasting the "garage_heater" setup network
//
// Behaviour:
//   * No stored SSID      -> AP_SETUP forever (nothing to retry).
//   * Boot connect fails  -> AP_SETUP, then every AP_HOLD_MS the AP is shut
//                            off and the home network is retried for
//                            STA_ATTEMPT_MS. Repeats until it connects.
//   * Connection drops    -> retry the home network for STA_ATTEMPT_MS
//                            (re-kicking WiFi.begin every STA_KICK_MS), then
//                            fall back to AP_SETUP and cycle as above.
//   * A phone is connected to the setup AP -> the AP is never shut off.
//   * Offline > REBOOT_AFTER_MS with stored creds and the heater idle ->
//     reboot as a last resort (same as the manual power-cycle workaround).
// ---------------------------------------------------------------------------

#define WIFI_HOSTNAME "Garage-Heater"
#define SETUP_AP_SSID "garage_heater"

static const unsigned long STA_ATTEMPT_MS = 45000;    // try home wifi this long
static const unsigned long STA_KICK_MS = 15000;       // re-issue begin() this often
static const unsigned long AP_HOLD_MS = 120000;       // stay in setup AP this long
static const unsigned long REBOOT_AFTER_MS = 1800000; // 30 min offline -> reboot

enum WifiState { STA_CONNECTED, STA_CONNECTING, AP_SETUP };

static volatile WifiState wifiState = AP_SETUP;
static unsigned long wifiStateSince = 0;
static unsigned long lastStaKick = 0;
static unsigned long offlineSince = 0;  // 0 = online
static volatile bool wifiCredsUpdated = false;
static UserSettableData* wifiUser = nullptr;

static const char* WifiStateName(WifiState s) {
  switch (s) {
    case STA_CONNECTED:
      return "Client";
    case STA_CONNECTING:
      return "Connecting";
    case AP_SETUP:
      return "AP";
  }
  return "Unknown";
}

static bool HaveStoredCreds() { return ssid.length() > 0 && ssid != "none"; }

static void LoadWifiCreds() {
  storedWifi.begin("Wifi", true);
  ssid = storedWifi.getString("ssid", "none");
  password = storedWifi.getString("password", "");
  storedWifi.end();
  if (password == "none") password = "";
}

// Push IP / mode to the shared struct used by the OLED and web UI
static void UpdateWifiDisplayInfo() {
  if (!wifiUser) return;
  String ip = (wifiState == AP_SETUP) ? WiFi.softAPIP().toString()
                                      : WiFi.localIP().toString();
  strlcpy(wifiUser->IPAddress, ip.c_str(), sizeof(wifiUser->IPAddress));
  strlcpy(wifiUser->WifiMode, WifiStateName(wifiState),
          sizeof(wifiUser->WifiMode));
}

static void SetWifiState(WifiState s) {
  if (s != wifiState) {
    Serial.printf("[WiFi] %s -> %s\n", WifiStateName(wifiState),
                  WifiStateName(s));
  }
  wifiState = s;
  wifiStateSince = millis();
  AP_Mode = (s == AP_SETUP);
  UpdateWifiDisplayInfo();
}

// Shut off the setup AP (if running) and start joining the home network
static void StartStation() {
  Serial.printf("[WiFi] Connecting to SSID '%s'\n", ssid.c_str());
  WiFi.softAPdisconnect(true);
  WiFi.setHostname(WIFI_HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem power-save causes drops on many routers
  WiFi.setAutoReconnect(true);
  // With multiple APs (mesh / Omada) on one SSID, the default fast scan joins
  // the FIRST AP it hears. Scan all channels and pick the strongest instead.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.disconnect();
  WiFi.begin(ssid.c_str(), password.c_str());
  lastStaKick = millis();
  SetWifiState(STA_CONNECTING);
}

// Stop trying the home network and broadcast the setup AP
static void StartSetupAP() {
  Serial.printf("[WiFi] Starting setup AP '%s'\n", SETUP_AP_SSID);
  WiFi.disconnect();
  WiFi.mode(WIFI_AP);
  WiFi.softAP(SETUP_AP_SSID);  // open network, default IP 192.168.4.1
  SetWifiState(AP_SETUP);
}

// Called from the web handler; the MaintainWifi task applies it
void RequestWifiCredsReload() { wifiCredsUpdated = true; }

String GetWifiStateName() { return WifiStateName(wifiState); }

// Blocking connect used once at boot (main loop task is WDT-subscribed)
static bool InitialConnect() {
  LoadWifiCreds();
  if (!HaveStoredCreds()) {
    Serial.println("[WiFi] No SSID stored in flash");
    return false;
  }
  StartStation();
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < STA_ATTEMPT_MS) {
    delay(500);
    esp_task_wdt_reset();
  }
  if (WiFi.status() == WL_CONNECTED) {
    SetWifiState(STA_CONNECTED);
    Serial.print("[WiFi] Connected, IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }
  Serial.printf("[WiFi] Boot connect failed (%s)\n",
                get_wifi_status(WiFi.status()).c_str());
  return false;
}

// Replaces placeholder with LED state value
String processor(const String& var) {
  String ledState;
  Serial.println(var);
  if (var == "STATE") {
    if (true) {
      ledState = "ON";
    } else {
      ledState = "OFF";
    }
    Serial.print(ledState);
    return ledState;
  }
  return String();
}

// String GetTemps() {
//   AsyncJsonResponse *response = new AsyncJsonResponse();
//   response->addHeader("Server", "ESP Async Web Server");
//   JsonObject &root = response->getRoot();
//   root["heap"] = ESP.getFreeHeap();
//   root["ssid"] = WiFi.SSID();
//   response->setLength();
//   request->send(response);
// }

// Running out of memory restarts the board, so refuse requests before that can happen.
// ESP.getFreeHeap() won't do: it also counts about 43 KB of instruction memory that replies can't use.
static const uint32_t MIN_FREE_HEAP = 40000;   // normally about 150000 bytes
static const uint32_t MIN_FREE_BLOCK = 16000;

static bool MemoryLow() {
  const uint32_t usable = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  return heap_caps_get_free_size(usable) < MIN_FREE_HEAP ||
         heap_caps_get_largest_free_block(usable) < MIN_FREE_BLOCK;
}

void SetupRoutes(UserSettableData* User) {
  server.addMiddleware([](AsyncWebServerRequest* request, ArMiddlewareNext next) {
    if (MemoryLow()) {
      request->send(503);
      return;
    }
    next();
  });

  // Route for root / web page
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(LittleFS, "/index.html", String(), false, processor);
  });
  // Route for settings page
  server.on("/settings.html", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(LittleFS, "/settings.html", "text/html");
  });
  // Route to load style.css file
  server.on("/style.css", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(LittleFS, "/style.css", "text/css");
  });

  // Route to load favicon.ico file
  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest* request) {
    request->send(LittleFS, "/favicon.ico", "image/x-icon");
  });

  //   // Route to load style.css file
  //   server.on("/gear.svg", HTTP_GET, [](AsyncWebServerRequest *request) {
  //     request->send(LittleFS, "/gear.svg", "image/x-icon");
  //   });

  // Route to set GPIO to HIGH
  server.on("/on", HTTP_GET, [User](AsyncWebServerRequest* request) {
    request->send(LittleFS, "/index.html", String(), false, processor);
  });

  server.on("/cgi-bin/setWifi", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              String ssid;
              String password;
              AsyncJsonResponse* response = new AsyncJsonResponse();

              response->setContentType("application/json");
              response->addHeader("Server", "ESP Async Web Server");
              response->setCode(200);
              JsonObject root = response->getRoot();

              if (request->hasParam("ssid") && request->hasParam("password")) {
                ssid = request->getParam("ssid")->value();
                password = request->getParam("password")->value();
                Serial.println("\n\nStoring new Wifi Info");
                Serial.print("ssid: ");
                Serial.print(ssid);
                Serial.print("   password: ");
                Serial.println(password);

                SaveWifiInfo(ssid, password);
                // MaintainWifi task applies the new creds (no reboot, and we
                // must not block the async web server task here)
                RequestWifiCredsReload();
                delete response;
                request->redirect("/");
              } else {
                root["failed"] = "must send in ?ssid=...&password=...";
                response->setCode(400);
                response->setLength();
                request->send(response);
              }
            });

  server.on("/cgi-bin/setMode", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              String param;
              AsyncJsonResponse* response = new AsyncJsonResponse();

              response->setContentType("application/json");
              response->addHeader("Server", "ESP Async Web Server");
              response->setCode(200);
              JsonObject root = response->getRoot();

              int selected_mode = 0;
              if (request->hasParam("mode")) {
                param = request->getParam("mode")->value();
                selected_mode = param.toInt();
              } else {
                root["failed"] = "must send in ?mode=int value between 1 and 3";
                response->setCode(400);
                response->setLength();
                request->send(response);
                return;
              }

              if (selected_mode == 1) {
                root["room_state"] = "UnOccupied";
              } else if (selected_mode == 2) {
                root["room_state"] = "Heat On";
              } else if (selected_mode == 3) {
                root["room_state"] = "Full Off";
              } else if (selected_mode == 4) {
                root["room_state"] = "Exhaust";
              } else if (selected_mode == 5) {
                root["room_state"] = "Force Fan";
              } else {
                root["room_state"] = "Unknown";
              }

              User->SELECTED_MODE = selected_mode;

              response->setLength();
              request->send(response);
            });

  server.on(
      "/cgi-bin/bumpHighTemp", HTTP_GET,
      [User](AsyncWebServerRequest* request) {
        String direction;
        AsyncJsonResponse* response = new AsyncJsonResponse();

        Serial.println("bump_high_temp");

        response->setContentType("application/json");
        response->addHeader("Server", "ESP Async Web Server");
        response->setCode(200);
        JsonObject root = response->getRoot();

        if (request->hasParam("direction")) {
          direction = request->getParam("direction")->value();
        } else {
          root["failed"] =
              "no parameter, must send in ?direction=up or &direction=down";
          response->setCode(400);
          response->setLength();
          request->send(response);
          return;
        }

        if (direction == "up" && User->HIGH_TEMP_SET <= 98) {
          root["changed_temp"] = direction;
          User->HIGH_TEMP_SET = User->HIGH_TEMP_SET + 1;
        } else if (direction == "down" && User->HIGH_TEMP_SET >= 32) {
          root["changed_temp"] = direction;
          User->HIGH_TEMP_SET = User->HIGH_TEMP_SET - 1;
        } else {
          root["failed"] = "must send in ?direction=up or &direction=down";
          response->setCode(400);
        }

        char temp[8];
        float temp_float = User->HIGH_TEMP_SET;
        sprintf(temp, "%.0f", temp_float);
        root["high_temp"] = temp;

        response->setLength();
        request->send(response);
      });

  server.on(
      "/cgi-bin/bumpLowTemp", HTTP_GET, [User](AsyncWebServerRequest* request) {
        Serial.println("bump_low_temp");

        String direction;
        AsyncJsonResponse* response = new AsyncJsonResponse();
        response->setContentType("application/json");
        response->addHeader("Server", "ESP Async Web Server");
        response->setCode(200);
        JsonObject root = response->getRoot();

        if (request->hasParam("direction")) {
          direction = request->getParam("direction")->value();
          Serial.print("parameter");
          Serial.println(direction);
        } else {
          root["failed"] =
              "no parameter, must send in ?direction=up or &direction=down";
          response->setCode(400);
          response->setLength();
          request->send(response);
          return;
        }

        if (direction == "up" && User->LOW_TEMP_SET <= 80) {
          root["low_temp"] = direction;
          User->LOW_TEMP_SET = User->LOW_TEMP_SET + 1;
        } else if (direction == "down" && User->LOW_TEMP_SET >= 32) {
          root["changed_temp"] = direction;
          User->LOW_TEMP_SET = User->LOW_TEMP_SET - 1;
        } else {
          root["failed"] = "must send in ?direction=up or &direction=down";
          response->setCode(400);
        }
        char temp[8];
        float temp_float = User->LOW_TEMP_SET;
        sprintf(temp, "%.0f", temp_float);
        root["low_temp"] = temp;

        response->setLength();
        request->send(response);
      });

  server.on(
      "/cgi-bin/setHighTemp", HTTP_GET, [User](AsyncWebServerRequest* request) {
        String level;
        AsyncJsonResponse* response = new AsyncJsonResponse();

        response->setContentType("application/json");
        response->addHeader("Server", "ESP Async Web Server");
        response->setCode(200);
        JsonObject root = response->getRoot();

        float level_float = 0;
        if (request->hasParam("level")) {
          level = request->getParam("level")->value();
          level_float = level.toFloat();
        } else {
          root["failed"] = "must send in ?level=value value between 32 and 80";
          response->setCode(400);
          response->setLength();
          request->send(response);
          return;
        }

        if (level_float >= 32 && level_float <= 80) {
          root["high_temp"] = level;
          User->HIGH_TEMP_SET = level_float;
        } else {
          root["failed"] = "must send in ?level=value value between 32 and 80";
          response->setCode(400);
        }
        char temp[8];
        float temp_float = User->HIGH_TEMP_SET;
        sprintf(temp, "%.0f", temp_float);
        root["high_temp"] = temp;

        response->setLength();
        request->send(response);
      });

  server.on(
      "/cgi-bin/setLowTemp", HTTP_GET, [User](AsyncWebServerRequest* request) {
        String level;
        AsyncJsonResponse* response = new AsyncJsonResponse();

        response->setContentType("application/json");
        response->addHeader("Server", "ESP Async Web Server");
        response->setCode(200);
        JsonObject root = response->getRoot();

        float level_float = 0;
        if (request->hasParam("level")) {
          level = request->getParam("level")->value();
          level_float = level.toFloat();
        } else {
          root["failed"] = "must send in ?level=value value between 32 and 80";
          response->setCode(400);
          response->setLength();
          request->send(response);
          return;
        }

        if (level_float >= 32 && level_float <= 80) {
          root["low_temp"] = level;
          User->LOW_TEMP_SET = level_float;
        } else {
          root["failed"] = "must send in ?level=value value between 32 and 80";
          response->setCode(400);
        }
        char temp[8];
        float temp_float = User->LOW_TEMP_SET;
        sprintf(temp, "%.0f", temp_float);
        root["low_temp"] = temp;

        response->setLength();
        request->send(response);
      });

  server.on("/cgi-bin/getTemps", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              AsyncJsonResponse* response = new AsyncJsonResponse();

              response->setContentType("application/json");
              response->addHeader("Server", "ESP Async Web Server");
              response->setCode(200);
              JsonObject root = response->getRoot();

              char lower_vent_temp[8];
              char in_room_temp[8];
              char on_board_temp[8];

              char high_temp[8];
              char low_temp[8];

              float lower_vent = User->SENSOR_TEMPS.LOWER_VENT_TEMP;
              float in_room = User->SENSOR_TEMPS.IN_ROOM_TEMP;
              float on_board = User->SENSOR_TEMPS.ON_BOARD_TEMP;

              float high = User->HIGH_TEMP_SET;
              float low = User->LOW_TEMP_SET;

              int selected_mode = User->SELECTED_MODE;

              sprintf(lower_vent_temp, "%.1f", lower_vent);
              sprintf(in_room_temp, "%.1f", in_room);
              sprintf(on_board_temp, "%.1f", on_board);

              sprintf(high_temp, "%.0f", high);
              sprintf(low_temp, "%.0f", low);

              root["lower_vent_temp"] = lower_vent_temp;
              root["in_room_temp"] = in_room_temp;
              root["on_board_temp"] = on_board_temp;

              // Add sensor connection status
              root["on_board_temp_connected"] =
                  User->SENSOR_TEMPS.ON_BOARD_TEMP_CONNECTED;
              root["in_room_temp_connected"] =
                  User->SENSOR_TEMPS.IN_ROOM_TEMP_CONNECTED;
              root["lower_vent_temp_connected"] =
                  User->SENSOR_TEMPS.LOWER_VENT_TEMP_CONNECTED;
              root["sensors_valid"] = User->SENSOR_TEMPS.SENSORS_VALID;
              root["fan_failure"] = User->SENSOR_TEMPS.FAN_FAILURE_DETECTED;
              root["gas_on"] = User->GAS_ON;
              root["fan_on"] = User->FAN_ON;
              root["exhaust_on"] = User->EXHAUST_ON;
              root["system_status"] = User->SYSTEM_STATUS;

              root["high_temp"] = high_temp;
              root["low_temp"] = low_temp;

              // Add cycle timing to response (extern from main.cpp)
              extern unsigned long gasMaxRunTime;
              extern unsigned long gasRestTime;
              char gas_on_str[8];
              char gas_rest_str[8];
              sprintf(gas_on_str, "%.1f", gasMaxRunTime / 60000.0);
              sprintf(gas_rest_str, "%.1f", gasRestTime / 60000.0);
              root["gas_on_time"] = gas_on_str;
              root["gas_rest_time"] = gas_rest_str;

              if (selected_mode == 1) {
                root["room_state"] = "UnOccupied";
              } else if (selected_mode == 2) {
                root["room_state"] = "Heat On";
              } else if (selected_mode == 3) {
                root["room_state"] = "Full Off";
              } else if (selected_mode == 4) {
                root["room_state"] = "Exhaust";
              } else if (selected_mode == 5) {
                root["room_state"] = "Force Fan";
              } else {
                root["room_state"] = "Unknown";
              }

              response->setLength();
              request->send(response);
            });

  // System info endpoint for diagnostics
  server.on("/cgi-bin/sysinfo", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              AsyncJsonResponse* response = new AsyncJsonResponse();
              response->setContentType("application/json");
              response->setCode(200);
              JsonObject root = response->getRoot();

              // Uptime
              unsigned long uptimeSeconds = millis() / 1000;
              unsigned long days = uptimeSeconds / 86400;
              unsigned long hours = (uptimeSeconds % 86400) / 3600;
              unsigned long minutes = (uptimeSeconds % 3600) / 60;
              unsigned long seconds = uptimeSeconds % 60;

              char uptimeStr[64];
              if (days > 0) {
                sprintf(uptimeStr, "%lud %luh %lum %lus", days, hours, minutes,
                        seconds);
              } else if (hours > 0) {
                sprintf(uptimeStr, "%luh %lum %lus", hours, minutes, seconds);
              } else if (minutes > 0) {
                sprintf(uptimeStr, "%lum %lus", minutes, seconds);
              } else {
                sprintf(uptimeStr, "%lus", seconds);
              }
              root["uptime"] = uptimeStr;
              root["uptime_seconds"] = uptimeSeconds;

              // Memory
              root["free_heap"] = ESP.getFreeHeap();
              root["heap_size"] = ESP.getHeapSize();
              root["free_sketch_space"] = ESP.getFreeSketchSpace();
              root["sketch_size"] = ESP.getSketchSize();

              // WiFi
              root["wifi_ssid"] = WiFi.SSID();
              root["wifi_rssi"] = WiFi.RSSI();
              int rssi = WiFi.RSSI();
              int quality = 2 * (rssi + 100);  // Convert to percentage
              if (quality > 100) quality = 100;
              if (quality < 0) quality = 0;
              root["wifi_quality"] = quality;
              root["wifi_ip"] = User->IPAddress;
              root["wifi_mode"] = GetWifiStateName();
              root["wifi_bssid"] = WiFi.BSSIDstr();  // which AP we're on
              root["wifi_channel"] = WiFi.channel();
              root["wifi_mac"] = WiFi.macAddress();

              // Chip info
              root["chip_model"] = ESP.getChipModel();
              root["chip_cores"] = ESP.getChipCores();
              root["cpu_freq"] = ESP.getCpuFreqMHz();

              response->setLength();
              request->send(response);
            });

  // Adjust gas on time
  server.on("/cgi-bin/adjustGasOnTime", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              extern unsigned long gasMaxRunTime;
              extern Preferences storedCycleTimes;

              if (request->hasParam("delta")) {
                float delta = request->getParam("delta")->value().toFloat();
                float currentMinutes = gasMaxRunTime / 60000.0;
                float newMinutes = currentMinutes + delta;

                // Limit between 1 and 15 minutes
                if (newMinutes < 1.0) newMinutes = 1.0;
                if (newMinutes > 15.0) newMinutes = 15.0;

                gasMaxRunTime = (unsigned long)(newMinutes * 60000);

                // Save to preferences
                storedCycleTimes.begin("cycleTimes", false);
                storedCycleTimes.putULong("gasOnTime", gasMaxRunTime);
                storedCycleTimes.end();

                Serial.print("Gas On Time adjusted to: ");
                Serial.print(newMinutes);
                Serial.println(" minutes");
              }

              AsyncJsonResponse* response = new AsyncJsonResponse();
              response->setContentType("application/json");
              response->setCode(200);
              JsonObject root = response->getRoot();

              char gas_on_str[8];
              sprintf(gas_on_str, "%.1f", gasMaxRunTime / 60000.0);
              root["gas_on_time"] = gas_on_str;

              response->setLength();
              request->send(response);
            });

  // Adjust gas rest time
  server.on("/cgi-bin/adjustGasRestTime", HTTP_GET,
            [User](AsyncWebServerRequest* request) {
              extern unsigned long gasRestTime;
              extern Preferences storedCycleTimes;

              if (request->hasParam("delta")) {
                float delta = request->getParam("delta")->value().toFloat();
                float currentMinutes = gasRestTime / 60000.0;
                float newMinutes = currentMinutes + delta;

                // Limit between 0.5 and 10 minutes
                if (newMinutes < 0.5) newMinutes = 0.5;
                if (newMinutes > 10.0) newMinutes = 10.0;

                gasRestTime = (unsigned long)(newMinutes * 60000);

                // Save to preferences
                storedCycleTimes.begin("cycleTimes", false);
                storedCycleTimes.putULong("gasRestTime", gasRestTime);
                storedCycleTimes.end();

                Serial.print("Gas Rest Time adjusted to: ");
                Serial.print(newMinutes);
                Serial.println(" minutes");
              }

              AsyncJsonResponse* response = new AsyncJsonResponse();
              response->setContentType("application/json");
              response->setCode(200);
              JsonObject root = response->getRoot();

              char gas_rest_str[8];
              sprintf(gas_rest_str, "%.1f", gasRestTime / 60000.0);
              root["gas_rest_time"] = gas_rest_str;

              response->setLength();
              request->send(response);
            });

  // Reboot endpoint
  server.on("/cgi-bin/reboot", HTTP_GET, [](AsyncWebServerRequest* request) {
    AsyncJsonResponse* response = new AsyncJsonResponse();
    response->setContentType("application/json");
    response->setCode(200);
    JsonObject root = response->getRoot();
    root["status"] = "rebooting";
    response->setLength();
    request->send(response);

    Serial.println("\n\nManual reboot requested!\n\n");
    RequestRestart();
  });

  // Format LittleFS endpoint - clears filesystem
  server.on("/cgi-bin/formatfs", HTTP_POST, [](AsyncWebServerRequest* request) {
    AsyncJsonResponse* response = new AsyncJsonResponse();
    response->setContentType("application/json");
    response->setCode(200);
    JsonObject root = response->getRoot();

    Serial.println("\n\nFormatting LittleFS...");
    LittleFS.end();
    bool success = LittleFS.format();
    bool mounted = LittleFS.begin(true);

    if (success && mounted) {
      root["status"] = "formatted";
      Serial.println("LittleFS formatted and mounted successfully!");
    } else {
      root["status"] = "error";
      root["format_ok"] = success;
      root["mount_ok"] = mounted;
      Serial.println("LittleFS format/mount failed!");
    }

    response->setLength();
    request->send(response);
  });

  // OTA Firmware Update Handler
  server.on(
      "/update", HTTP_POST,
      [](AsyncWebServerRequest* request) {
        // Simple authentication check
        if (!request->authenticate("admin", OTA_PASSWORD)) {
          return request->requestAuthentication();
        }
        bool shouldReboot = !Update.hasError();
        AsyncWebServerResponse* response = request->beginResponse(
            200, "text/plain", shouldReboot ? "OK" : "FAIL");
        response->addHeader("Connection", "close");
        request->send(response);
        if (shouldReboot) RequestRestart();
      },
      [](AsyncWebServerRequest* request, String filename, size_t index,
         uint8_t* data, size_t len, bool final) {
        // Without this, data was written before the password was checked
        if (!request->authenticate("admin", OTA_PASSWORD)) return;
        if (!index) {
          Serial.printf("Update Start: %s\n", filename.c_str());
          if (!Update.begin((ESP.getFreeSketchSpace() - 0x1000) & 0xFFFFF000)) {
            Update.printError(Serial);
          }
        }
        if (!Update.hasError()) {
          if (Update.write(data, len) != len) {
            Update.printError(Serial);
          }
        }
        if (final) {
          if (Update.end(true)) {
            Serial.printf("Update Success: %uB\n", index + len);
          } else {
            Update.printError(Serial);
          }
        }
      });
}

// String IpAddress2String(const IPAddress &ipAddress) {
//   return String(ipAddress[0]) + String(".") + String(ipAddress[1]) +
//          String(".") + String(ipAddress[2]) + String(".") +
//          String(ipAddress[3]);
// }

void SetupWebServerWithWifi(UserSettableData* UserData) {
  wifiUser = UserData;
  WiFi.persistent(false);  // we store creds ourselves; don't wear flash

  if (InitialConnect()) {
    offlineSince = 0;
  } else {
    offlineSince = millis();
    StartSetupAP();
  }

  SetupRoutes(UserData);
  server.begin();
}

// Background task: keeps the heater on the home network, falling back to the
// setup AP and periodically retrying. See state description at top of file.
void MaintainWifi(void* pvParameters) {
  unsigned long lastStatusLog = 0;

  while (1) {
    unsigned long now = millis();

    // New credentials submitted from the web UI - try them right away
    if (wifiCredsUpdated) {
      wifiCredsUpdated = false;
      vTaskDelay(pdMS_TO_TICKS(2000));  // let the HTTP response go out
      LoadWifiCreds();
      Serial.println("[WiFi] New credentials received");
      if (HaveStoredCreds()) {
        if (offlineSince == 0) offlineSince = millis();
        StartStation();
      }
      continue;
    }

    bool linkUp = (WiFi.status() == WL_CONNECTED);

    switch (wifiState) {
      case STA_CONNECTED:
        if (!linkUp) {
          Serial.printf("[WiFi] Connection lost (%s), retrying\n",
                        get_wifi_status(WiFi.status()).c_str());
          offlineSince = now;
          lastStaKick = now;
          SetWifiState(STA_CONNECTING);
        }
        break;

      case STA_CONNECTING:
        if (linkUp) {
          Serial.print("[WiFi] Connected, IP: ");
          Serial.println(WiFi.localIP());
          offlineSince = 0;
          SetWifiState(STA_CONNECTED);
        } else if (now - wifiStateSince > STA_ATTEMPT_MS) {
          Serial.println("[WiFi] Home network unavailable, starting setup AP");
          StartSetupAP();
        } else if (now - lastStaKick > STA_KICK_MS) {
          // Arduino auto-reconnect ignores some disconnect reasons; kick it
          Serial.println("[WiFi] Re-issuing connect");
          WiFi.disconnect();
          WiFi.begin(ssid.c_str(), password.c_str());
          lastStaKick = now;
        }
        break;

      case AP_SETUP:
        if (HaveStoredCreds() && now - wifiStateSince > AP_HOLD_MS) {
          if (WiFi.softAPgetStationNum() > 0) {
            // Someone is on the setup page - don't yank the AP from under them
            wifiStateSince = now - AP_HOLD_MS + 30000;  // re-check in 30s
          } else {
            Serial.println("[WiFi] Retrying home network");
            StartStation();
          }
        }
        break;
    }

    // Last resort: a full reboot (what the manual workaround did). Only when
    // the heater is idle and nobody is using the setup AP.
    if (HaveStoredCreds() && offlineSince != 0 &&
        now - offlineSince > REBOOT_AFTER_MS && wifiUser &&
        !wifiUser->GAS_ON && !wifiUser->FAN_ON &&
        WiFi.softAPgetStationNum() == 0) {
      Serial.println("[WiFi] Offline too long, rebooting");
      vTaskDelay(pdMS_TO_TICKS(500));
      ESP.restart();
    }

    if (now - lastStatusLog > 60000) {
      lastStatusLog = now;
      Serial.printf("[WiFi] state=%s status=%s ip=%s\n",
                    WifiStateName(wifiState),
                    get_wifi_status(WiFi.status()).c_str(),
                    wifiUser ? wifiUser->IPAddress : "?");
    }

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}