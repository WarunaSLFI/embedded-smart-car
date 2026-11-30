/*
############################################################
>>  Embedded Projects 1 - Final demonstration (ESP8266)
>>
>>  Serves the control webpage (stored inside this sketch, so only
>>  ONE normal upload is needed - no SPIFFS data upload) and forwards the
>>  button presses to the Arduino Mega over UART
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

// WiFi name and password are in secrets.h (not in git).
// Copy secrets.example.h to secrets.h and fill in your own values.
#include "secrets.h"

const unsigned long SERIAL_BAUD = 115200;     // same as the Mega

const int MAX_DRIVE_CM = 50;
const int MAX_TURN_DEG = 360;
const int SPEED_MIN_PERCENT = 30;
const int SPEED_MAX_PERCENT = 100;

ESP8266WebServer server(80);

// The whole webpage (HTML + CSS + JavaScript), stored in flash memory
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML>
<html lang="en">
<head>
	<meta charset="UTF-8">
	<title>Wroom Wroom!</title>
	<meta name="viewport" content="width=device-width, initial-scale=1">
	<style>
html {
  font-family: Helvetica, Arial, sans-serif;
  text-align: center;
}

body {
  margin: 0;
  padding: 10px;
}

main {
  max-width: 420px;
}

h1 {
  font-size: 24px;
  margin: 16px 0 8px;
}

/* ---- Drive buttons ---- */
.container {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 15px;
}

.button {
  user-select: none;
  background-color: #46ff46;
  border: none;
  color: #555555;
  font-size: 22px;
  cursor: pointer;
  width: 190px;
  height: 90px;
  border-radius: 5px;
}

.button2 {
  background-color: #555555;
  color: #46ff46;
}

.button:active, .arrow:active, .set-button:active {
  opacity: 0.7;
}

/* ---- Compass slider ---- */
#compassSlider {
  width: 100%;
  accent-color: #46ff46;
}

#compassValue {
  font-size: 1.5em;
  margin-top: 6px;
}

/* ---- Speed box + direction arrows ---- */
.bottom {
  display: flex;
  justify-content: space-between;
  align-items: flex-start;
  margin-top: 20px;
  gap: 10px;
}

.speed {
  text-align: left;
  font-size: 20px;
}

.speed-row {
  display: flex;
  gap: 6px;
  margin-top: 6px;
}

#speedInput {
  width: 110px;
  height: 36px;
  font-size: 20px;
  border: 2px solid #333333;
  padding: 0 6px;
}

#speedInput.invalid {
  border-color: #d00000;
  background-color: #ffe5e5;
}

.set-button {
  font-size: 18px;
  padding: 0 12px;
  border: none;
  border-radius: 5px;
  background-color: #555555;
  color: #46ff46;
  cursor: pointer;
}

.warning {
  color: #d00000;
  font-size: 16px;
  margin-top: 6px;
  font-weight: bold;
}

.ok {
  color: #1a8f1a;
  font-size: 16px;
  margin-top: 6px;
}

/* Arrow buttons drawn with clip-path */
.arrows {
  display: grid;
  grid-template-columns: 90px 90px;
  grid-template-rows: 110px 60px;
  gap: 8px;
}

.arrow {
  border: none;
  background-color: #50008c;
  color: white;
  font-size: 17px;
  cursor: pointer;
}

.north {
  clip-path: polygon(50% 0, 100% 35%, 72% 35%, 72% 100%, 28% 100%, 28% 35%, 0 35%);
  padding-top: 25px;
}

.south {
  clip-path: polygon(28% 0, 72% 0, 72% 65%, 100% 65%, 50% 100%, 0 65%, 28% 65%);
  padding-bottom: 25px;
}

.west {
  clip-path: polygon(0 50%, 30% 0, 30% 22%, 100% 22%, 100% 78%, 30% 78%, 30% 100%);
  padding-left: 18px;
}

.east {
  clip-path: polygon(0 22%, 70% 22%, 70% 0, 100% 50%, 70% 100%, 70% 78%, 0 78%);
  padding-right: 18px;
}
</style>
	
</head>
<body>
	<main>
		<h1>Motor Control</h1>
		<div class="container">
			<button class="button" onclick="move(10)">FORWARDS<br>10cm</button>
			<button class="button" onclick="move(50)">FORWARDS<br>50cm</button>
			<button class="button button2" onclick="move(-10)">BACKWARDS<br>10cm</button>
			<button class="button button2" onclick="move(-50)">BACKWARDS<br>50cm</button>
		</div>

		<h1>Compass Control</h1>
		<!-- Relative turn -360..360 (steps of 5), sent when the slider is released -->
		<input type="range" min="-360" max="360" step="5" id="compassSlider"
			oninput="updateCompass(this.value)" onchange="sendCompassValue(this.value)" value="0"/>
		<div id="compassValue">0°</div>

		<div class="bottom">
			<!-- Speed text box: checked in script.js before it is sent -->
			<div class="speed">
				<label for="speedInput">Speed (30-100 %):</label>
				<div class="speed-row">
					<input type="text" id="speedInput" inputmode="numeric" placeholder="e.g. 80">
					<button class="set-button" onclick="sendSpeed()">Set</button>
				</div>
				<div id="speedWarning" class="warning" hidden>⚠ Enter a whole number 30-100</div>
				<div id="speedOk" class="ok" hidden>✔ Speed set</div>
			</div>

			<!-- Face a compass direction -->
			<div class="arrows">
				<button class="arrow north" onclick="findDirection('North')">North</button>
				<button class="arrow south" onclick="findDirection('South')">South</button>
				<button class="arrow west" onclick="findDirection('West')">West</button>
				<button class="arrow east" onclick="findDirection('East')">East</button>
			</div>
		</div>
	</main>
<script>
const SPEED_MIN = 30;	// same limits as in the ESP and Mega code
const SPEED_MAX = 100;

const compassSlider = document.getElementById('compassSlider');
const speedInput = document.getElementById('speedInput');
const speedWarning = document.getElementById('speedWarning');
const speedOk = document.getElementById('speedOk');


// Start with the slider in the middle (0 degrees)
compassSlider.value = 0;
updateCompass(0);

// Enter in the speed box works like the Set button
speedInput.addEventListener('keydown', (event) => {
	if (event.key === 'Enter') sendSpeed();
});


// ---- Driving ----

// distance in cm, negative = backwards
function move(distance) {
	fetch(`/move?cm=${distance}`);
	console.log('Move', distance);
}


// ---- Compass ----

// Shows the slider value while it is being dragged
function updateCompass(pos) {
	document.getElementById('compassValue').innerText = `${pos}°`;
}

// Sends the relative turn when the slider is released
function sendCompassValue(pos) {
	fetch(`/compass?value=${pos}`);
	console.log('Turn', pos);
}

// Turns the car to face North, East, South or West
function findDirection(direction) {
	fetch(`/find?dir=${direction}`);
	console.log('Find', direction);
}


// ---- Speed ----

// Checks the text box value. Only a whole number SPEED_MIN..SPEED_MAX
// is sent; anything else shows a warning next to the box.
function sendSpeed() {
	const text = speedInput.value.trim();
	const isWholeNumber = /^\d+$/.test(text);
	const speed = Number(text);

	if (!isWholeNumber || speed < SPEED_MIN || speed > SPEED_MAX) {
		showSpeedResult(false);
		return;
	}

	fetch(`/speed?value=${speed}`)
		.then((response) => showSpeedResult(response.ok))	// the ESP checks the value too
		.catch(() => showSpeedResult(false));
	console.log('Speed', speed);
}

function showSpeedResult(ok) {
	speedWarning.hidden = ok;
	speedOk.hidden = !ok;
	speedInput.classList.toggle('invalid', !ok);
}
</script>
</body>
</html>
)rawliteral";


void setup() {
  Serial.begin(SERIAL_BAUD);

  // Join the WiFi. Nothing is printed while waiting, because
  // everything printed goes to the Mega as a command.
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }
  Serial.println();
  Serial.println("IP:" + WiFi.localIP().toString());   // shown on the Mega's LCD

  // Webpage
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });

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
