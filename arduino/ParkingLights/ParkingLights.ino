const int redLED = 6;
const int greenLED = 7;
const int cybotSignal = A0; // from cybot PE5

// cybot PE5: low = idle, high = parked, switching every 0.5 s = moving
const unsigned long MOVING_MS = 700; // signal changed this recently: still moving

bool lastLevel = false;
unsigned long lastChange = 0;

void setup() {
    pinMode(cybotSignal, INPUT);
    pinMode(redLED, OUTPUT);
    pinMode(greenLED, OUTPUT);
    analogReadResolution(10);
}

void loop() {
    bool level = analogRead(cybotSignal) > 340; // tiva 3.3 V reads about 675
    unsigned long now = millis();

    if (level != lastLevel) {
        lastLevel = level;
        lastChange = now;
    }

    bool moving = now - lastChange < MOVING_MS;
    bool parked = !moving && level;
    bool redPhase = (now / 500UL) % 2 == 0;

    digitalWrite(redLED, moving && redPhase);
    digitalWrite(greenLED, parked);
}
