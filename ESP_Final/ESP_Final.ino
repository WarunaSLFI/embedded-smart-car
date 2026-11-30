/*
############################################################
>>  Embedded Projects 1 - Final demonstration (ESP8266)
>>
>>  Serves the control webpage (files in the data folder, SPIFFS)
>>  and forwards the button presses to the Arduino Mega over UART
>>  (ESP TX -> Mega RX0) as text lines:
>>    Move:<cm>     -50 ... 50 (webpage uses 10 and 50)
>>    Turn:<deg>    -360 ... 360 (relative, + = right)
>>    Find:<North|East|South|West>
>>    Speed:<%>     30 ... 100
>>    IP:<address>  sent once after joining the WiFi
>>
>>  Every value is checked here before it is sent. A bad value is
>>  answered with HTTP 400, and the webpage shows a warning.
>>
>>  Serial.begin() MUST use the same baud rate as the Mega code.
############################################################
*/

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <FS.h>

// WiFi name and password are in secrets.h (not in git).
// Copy secrets.example.h to secrets.h and fill in your own values.
#include "secrets.h"

const unsigned long SERIAL_BAUD = 115200;     // same as the Mega

const int MAX_DRIVE_CM = 50;
const int MAX_TURN_DEG = 360;
const int SPEED_MIN_PERCENT = 30;
const int SPEED_MAX_PERCENT = 100;

ESP8266WebServer server(80);


void setup() {
  Serial.begin(SERIAL_BAUD);

  SPIFFS.begin();

  // Join the WiFi. Nothing is printed while waiting, because
  // everything printed goes to the Mega as a command.
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }
  Serial.println();
  Serial.println("IP:" + WiFi.localIP().toString());   // shown on the Mega's LCD

  // Webpage files
  server.serveStatic("/", SPIFFS, "/index.html");
  server.serveStatic("/style.css", SPIFFS, "/style.css");
  server.serveStatic("/script.js", SPIFFS, "/script.js");
  server.serveStatic("/favicon.ico", SPIFFS, "/favicon.png");

  // Commands from the webpage
  server.on("/move", handleMove);             // /move?cm=10
  server.on("/compass", handleCompass);       // /compass?value=-90
  server.on("/find", handleFind);             // /find?dir=North
  server.on("/speed", handleSpeed);           // /speed?value=60
  server.onNotFound(handleNotFound);

  server.begin();
}

void loop() {
  server.handleClient();
}


// ---- Helpers ----

// Reads a whole number from the URL argument 'name'.
// False if it is missing or not purely a number.
bool readIntArg(const String& name, int& value) {
  if (!server.hasArg(name)) return false;
  String text = server.arg(name);
  text.trim();
  if (text.length() == 0) return false;

  for (unsigned int i = 0; i < text.length(); i++) {
    char c = text[i];
    bool sign = (i == 0 && (c == '-' || c == '+'));
    if (!sign && !isDigit(c)) return false;
  }
  if (text.length() > 5) return false;        // far outside every valid range
  value = text.toInt();
  return true;
}

void sendBadRequest(const char* message) {
  server.send(400, "text/plain", message);
}


// ---- Command handlers ----

void handleMove() {
  int cm;
  if (!readIntArg("cm", cm) || cm == 0 || abs(cm) > MAX_DRIVE_CM) {
    sendBadRequest("Distance must be -50..50");
    return;
  }
  Serial.println("Move:" + String(cm));
  server.send(200, "text/plain", "OK");
}

void handleCompass() {
  int deg;
  if (!readIntArg("value", deg) || abs(deg) > MAX_TURN_DEG) {
    sendBadRequest("Turn must be -360..360");
    return;
  }
  Serial.println("Turn:" + String(deg));
  server.send(200, "text/plain", "OK");
}

void handleFind() {
  String dir = server.arg("dir");
  if (dir != "North" && dir != "East" && dir != "South" && dir != "West") {
    sendBadRequest("Direction must be North, East, South or West");
    return;
  }
  Serial.println("Find:" + dir);
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  int speed;
  if (!readIntArg("value", speed) || speed < SPEED_MIN_PERCENT || speed > SPEED_MAX_PERCENT) {
    sendBadRequest("Speed must be 30..100");
    return;
  }
  Serial.println("Speed:" + String(speed));
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  server.send(404, "text/plain", "404: Not Found");
}
