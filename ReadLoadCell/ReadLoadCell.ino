#include "HX711.h"

const int LOADCELL_DOUT_PIN = 41;  // DAT
const int LOADCELL_SCK_PIN  = 40;  // CLK

HX711 scale;

void setup() {
  Serial.begin(115200);
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);

  Serial.println("Taring... keep the load cell unloaded.");
  delay(500);
  scale.tare();          // set current reading as zero
  Serial.println("Ready.");
}

// Commands from the PC (single character):
//   'T' -> tare, then reply "TARE_DONE"
void handleCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'T') {
      scale.tare();
      Serial.println("TARE_DONE");
    }
  }
}

void loop() {
  handleCommands();

  if (scale.wait_ready_timeout(1000)) {
    long raw = scale.get_value(20);
    Serial.print("Value: ");
    Serial.println(raw);
  } else {
    Serial.println("HX711 not found. Check wiring.");
  }
  delay(10);
}
