#include <Arduino.h>
#include <ParkingController.h>

ParkingController controller(2); // Choose an interrupt-capable pin for your board.
uint32_t lastReportMs = 0;

void setup() {
    Serial.begin(115200);
    // Counters normally survive end()/begin(). Reset while stopped if desired.
    controller.resetStatistics();
    if (!controller.begin()) {
        Serial.println("Controller could not start.");
    }
}

void loop() {
    const uint32_t nowMs = millis();
    if (static_cast<uint32_t>(nowMs - lastReportMs) < 1000) {
        return;
    }
    lastReportMs = nowMs;

    // One consistent capture, without consuming controller.read().
    const ParkingControllerSnapshot capture = controller.snapshot();
    Serial.print("Received: ");
    Serial.print(capture.receivedFrames);
    Serial.print("  Rejected candidates: ");
    Serial.print(capture.invalidFrames);
    if (!capture.hasFrame) {
        Serial.println("  Waiting for a frame");
        return;
    }

    // Read millis() AFTER snapshot() so a newer capture cannot yield a huge age.
    Serial.print("  Age (ms): ");
    Serial.print(static_cast<uint32_t>(millis() - capture.lastFrameMs));
    Serial.print("  Raw A/B/C/D: ");
    Serial.print(capture.frame.sensorA);
    Serial.print(' ');
    Serial.print(capture.frame.sensorB);
    Serial.print(' ');
    Serial.print(capture.frame.sensorC);
    Serial.print(' ');
    Serial.println(capture.frame.sensorD);
}
