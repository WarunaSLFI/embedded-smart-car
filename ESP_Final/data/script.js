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
