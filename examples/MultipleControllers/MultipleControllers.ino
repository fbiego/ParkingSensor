#include <Arduino.h>
#include <ParkingController.h>

// Choose two interrupt-capable pins for your board (these suit ESP32).
ParkingController frontController(32);
ParkingController rearController(33);

void printFrame(const char *name, ParkingController &controller) {
    ParkingControllerFrame frame;
    if (controller.read(frame)) {
        // Raw values are tenths of a metre; 255 means no reading.
        Serial.print(name);
        Serial.print(" A/B/C/D: ");
        Serial.print(frame.sensorA);
        Serial.print(' ');
        Serial.print(frame.sensorB);
        Serial.print(' ');
        Serial.print(frame.sensorC);
        Serial.print(' ');
        Serial.println(frame.sensorD);
    }
}

void setup() {
    Serial.begin(115200);
    if (!frontController.begin()) {
        Serial.println("Front controller could not start.");
    }
    if (!rearController.begin()) {
        Serial.println("Rear controller could not start.");
    }
}

void loop() {
    printFrame("Front", frontController);
    printFrame("Rear", rearController);
}
