#include <ParkingDisplay.h>

// Use separate signal pins for independent displays.
ParkingDisplay frontDisplay(32);
ParkingDisplay rearDisplay(33);

void setup() {
    frontDisplay.begin();
    rearDisplay.begin();
    frontDisplay.setDistancesMeters(1.2f, 0.8f, 2.0f, 1.5f);
    rearDisplay.setDistancesMeters(0.5f, 0.3f, 1.0f, 0.7f);
}

void loop() {
    frontDisplay.update();
    rearDisplay.update();
}
