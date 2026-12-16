// ReadLoadCell2.ino - reads NUM_CELLS load cells (one HX711 each) and streams their values
// to the PC, for force_test2.py. Same idea as ReadLoadCell.ino, with a load cell number
// added to each value.
//
// The HX711s are read WITHOUT blocking: every time one of them has a new reading, it is
// added to that load cell's sum; after NUM_AVERAGE readings, the average minus the tare
// is the value sent (same as scale.get_value(NUM_AVERAGE) in ReadLoadCell.ino, but the
// load cells do not wait for each other).
//
// Lines sent (115200 baud):
//   SEND_MODE = SEND_EACH : one line per value, as soon as a load cell has a new value
//                           "Value <n>: <raw>"            e.g. "Value 2: -1532"
//   SEND_MODE = SEND_ALL  : one line when EVERY load cell has a new value
//                           "Values: <raw1> <raw2> <raw3>" e.g. "Values: -1532 870 12"
//                           (if one load cell gives no value, nothing is sent at all)
//   "HX711 <n> not found. Check wiring."   load cell n gave no reading for 1 s
//   "TARE_DONE"                            after the command 'T'
// Commands from the PC (single character):
//   'T' -> tare of all the load cells, then reply "TARE_DONE"
//
// force_test2.py reads both formats: SEND_MODE only needs to be changed here.

#include "HX711.h"

// ============================ SETTINGS TO EDIT ============================
const int NUM_CELLS = 3;                         // must match NUM_LOAD_CELLS in force_test2.py
// One HX711 per load cell, each with its OWN data (DOUT) and clock (SCK) pins.
// Load cell 1 keeps the pins of ReadLoadCell.ino. Change the others to your wiring.
const int DOUT_PINS[NUM_CELLS] = {49, 41, 33};   // DAT
const int SCK_PINS[NUM_CELLS]  = {48, 40, 32};   // CLK

const int NUM_AVERAGE = 20;      // readings averaged per value sent (get_value(20) in ReadLoadCell.ino)
const int TARE_READINGS = 10;    // readings averaged by the tare (default of scale.tare())
const unsigned long NOT_FOUND_TIMEOUT_MS = 1000;  // no reading for this long -> warning line

#define SEND_EACH 0
#define SEND_ALL  1
const int SEND_MODE = SEND_EACH; // SEND_EACH or SEND_ALL (see above)
// ==========================================================================

HX711 scales[NUM_CELLS];
long sums[NUM_CELLS];            // sum of the readings of the value being built
int counts[NUM_CELLS];           // number of readings in that sum
long latest[NUM_CELLS];          // SEND_ALL: last value of each load cell
bool fresh[NUM_CELLS];           // SEND_ALL: true if that value has not been sent yet
unsigned long lastReadingMs[NUM_CELLS];
unsigned long lastWarningMs[NUM_CELLS];

void resetValues() {
  for (int i = 0; i < NUM_CELLS; i++) {
    sums[i] = 0;
    counts[i] = 0;
    fresh[i] = false;
  }
}

// Tare of every load cell that answers (a missing one is skipped, so that TARE_DONE is
// always sent and the PC does not wait for nothing).
void tareAll() {
  for (int i = 0; i < NUM_CELLS; i++) {
    if (scales[i].wait_ready_timeout(NOT_FOUND_TIMEOUT_MS)) {
      scales[i].tare(TARE_READINGS);
    } else {
      Serial.print("HX711 ");
      Serial.print(i + 1);
      Serial.println(" not found. Check wiring.");
    }
  }
  resetValues();  // no value mixes readings from before and after the tare
  unsigned long now = millis();
  for (int i = 0; i < NUM_CELLS; i++) {
    lastReadingMs[i] = now;
  }
}

void handleCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'T') {
      tareAll();
      Serial.println("TARE_DONE");
    }
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NUM_CELLS; i++) {
    scales[i].begin(DOUT_PINS[i], SCK_PINS[i]);
    lastWarningMs[i] = 0;
  }
  Serial.println("Taring... keep the load cells unloaded.");
  delay(500);
  tareAll();
  Serial.println("Ready.");
}

void loop() {
  handleCommands();

  for (int i = 0; i < NUM_CELLS; i++) {
    unsigned long now = millis();
    if (scales[i].is_ready()) {
      sums[i] += scales[i].read();
      counts[i]++;
      lastReadingMs[i] = now;
      if (counts[i] >= NUM_AVERAGE) {
        long value = sums[i] / NUM_AVERAGE - scales[i].get_offset();
        sums[i] = 0;
        counts[i] = 0;
        if (SEND_MODE == SEND_EACH) {
          Serial.print("Value ");
          Serial.print(i + 1);
          Serial.print(": ");
          Serial.println(value);
        } else {
          latest[i] = value;
          fresh[i] = true;
        }
      }
    } else if (now - lastReadingMs[i] > NOT_FOUND_TIMEOUT_MS
               && now - lastWarningMs[i] > NOT_FOUND_TIMEOUT_MS) {
      Serial.print("HX711 ");
      Serial.print(i + 1);
      Serial.println(" not found. Check wiring.");
      lastWarningMs[i] = now;
    }
  }

  if (SEND_MODE == SEND_ALL) {
    bool all = true;
    for (int i = 0; i < NUM_CELLS; i++) {
      all = all && fresh[i];
    }
    if (all) {
      Serial.print("Values:");
      for (int i = 0; i < NUM_CELLS; i++) {
        Serial.print(" ");
        Serial.print(latest[i]);
        fresh[i] = false;
      }
      Serial.println();
    }
  }
}
