/* 
  Johnson-Counter Frequency Divider with Arduino Mega 2560
  Hardware:
    - SN74HC14N (Schmitt-trigger hex inverter) to square/clean the input waveform.
    - 74HC595 (used as 8-bit shift register; tie STCP to SHCP) configured as a Johnson (twisted-ring) counter by feeding !Q7 -> SER via a Schmitt inverter.
    - The cleaned input clocks SHCP (and STCP) of the 74HC595.
    - The Johnson counter provides an inherent divide-by-16 on each Qx tap (50% duty, different phases).
    - We read Q0 (divide-by-16) as our prescaled source and further divide it in software.
    - Arduino Mega initializes /MR and /OE of the 74HC595 for deterministic start-up.
  
  Mega 2560 specifics:
    External interrupts are available on multiple pins. We use INT1 on D3 for the prescaled tap.
    EICRA controls INT0..INT3; we configure rising edge for INT1.

  Features:
    - Outputs a square wave at the "final divided" frequency on pin OUT_PIN (D9, PWM-capable).
    - Prints estimated input frequency and current divide setting over Serial.
    - Accepts serial commands to set the software divide ratio:
        DIV <N>
        ?
    - Measures frequency by counting edges on the prescaled tap (Q0) and back-computing f_in ≈ f_q0 * 16.

  Connections (summary — see PDF for full diagram):
    SN74HC14:
      - IN_A (pin 1)  <- raw input via RC network (10k pullup to 5V, optional 100nF to GND; or direct if TTL)
      - OUT_A (pin 2) -> "CLEAN_CLK": to Mega D2 (optional) and to 74HC595 SHCP & STCP (tie)
      - OUT_B (pin 4) -> invert Q7 feedback (from 74HC595 Q7) back to SER
    74HC595:
      - SER (pin 14)  <- from SN74HC14 OUT_B (inverted Q7)
      - SHCP (11)     <- CLEAN_CLK
      - STCP (12)     <- CLEAN_CLK (tie together for immediate latch)
      - /MR  (10)     <- Mega D4 (active low)
      - /OE  (13)     <- GND (always enabled) or Mega D5 to control
      - Q0..Q7        -> available; Q0 -> Mega D3 (INT1) as prescaled source; Q7 -> feedback inverter input
    Arduino Mega 2560:
      - PRESCALE_IN (D3/INT1)  <- Q0 from 74HC595 (divide-by-16 tap)
      - MR_PIN (D4)            -> 74HC595 /MR (active low reset)
      - OE_PIN (D5)            -> 74HC595 /OE (active low) — set LOW to enable
      - OUT_PIN (D9)           -> Final divided output square wave
      - USB Serial             -> Commands/telemetry at 115200 baud

  Relationship:
    Final output toggles every "soft_div" edges of PRESCALE_IN.
    Therefore: f_out = (f_in / 16) / (2 * soft_div).

 
*/

#include <Arduino.h>

// ---------------- Pin definitions ----------------
const uint8_t PRESCALE_IN_PIN = 3;   // INT1: reads 74HC595 Q0 (Johnson counter ÷16 tap)
const uint8_t MR_PIN          = 4;   // Controls 74HC595 /MR (active low)
const uint8_t OE_PIN          = 5;   // Controls 74HC595 /OE (active low) — set LOW to enable
const uint8_t OUT_PIN         = 9;   // Toggled to produce final divided frequency output

// ---------------- Divider state ----------------
volatile uint32_t edge_count         = 0;       // Counts edges on PRESCALE_IN (Q0)
volatile uint32_t edges_since_toggle = 0;       // Counts edges toward toggling OUT_PIN
volatile uint32_t soft_div           = 1;       // Software divide ratio (>=1). OUT toggles every 'soft_div' edges (of Q0)
volatile bool out_state              = false;

// Frequency measurement
uint32_t meas_window_us = 250000;   // 250 ms gate time

// -------------- Interrupt Service Routine --------------
ISR(INT1_vect) { // PRESCALE_IN edges on INT1
  edge_count++;
  edges_since_toggle++;
  if (edges_since_toggle >= soft_div) {
    edges_since_toggle = 0;
    out_state = !out_state;
    digitalWrite(OUT_PIN, out_state ? HIGH : LOW);
  }
}

// -------------- Helpers --------------
void init595() {
  pinMode(MR_PIN, OUTPUT);
  pinMode(OE_PIN, OUTPUT);

  // Reset 74HC595: force all zeros
  digitalWrite(OE_PIN, LOW);      // enable outputs
  digitalWrite(MR_PIN, LOW);      // assert reset
  delay(2);
  digitalWrite(MR_PIN, HIGH);     // release reset
  // With Johnson feedback in hardware (!Q7 -> SER), the first clock edge will insert '1' and start the 16-state sequence.
}

void setupInterrupts() {
  pinMode(PRESCALE_IN_PIN, INPUT);         // from 74HC595 Q0
  pinMode(OUT_PIN, OUTPUT);
  digitalWrite(OUT_PIN, LOW);

  // Configure INT1 to trigger on rising edge
  // On ATmega2560, EICRA controls INT0..INT3. Bits ISC11:ISC10 set INT1 sense control.
  EICRA |= (1 << ISC11) | (1 << ISC10); // rising edge on INT1
  EIFR  |= (1 << INTF1);                // clear pending
  EIMSK |= (1 << INT1);                 // enable INT1
}

void printStatus(float f_in_est) {
  Serial.print(F("Divide-by-16 prescaler: Johnson via 74HC595. Software divide ratio (soft_div) = "));
  Serial.println(soft_div);
  Serial.print(F("Estimated input frequency f_in ≈ "));
  Serial.print(f_in_est, 2);
  Serial.println(F(" Hz"));
  Serial.print(F("Output frequency f_out ≈ f_in / (16 * 2 * soft_div) = "));
  if (f_in_est > 0.0f) {
    float fout = f_in_est / (16.0f * 2.0f * (float)soft_div);
    Serial.print(fout, 4);
  } else {
    Serial.print(F("N/A"));
  }
  Serial.println(F(" Hz"));
}

void parseCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  line.toUpperCase();
  if (line.startsWith("DIV")) {
    int sp = line.indexOf(' ');
    if (sp > 0) {
      String num = line.substring(sp + 1);
      num.trim();
      long val = num.toInt();
      if (val < 1) val = 1;
      noInterrupts();
      soft_div = (uint32_t)val;
      edges_since_toggle = 0;
      interrupts();
      Serial.print(F("OK: soft_div="));
      Serial.println(soft_div);
    } else {
      Serial.println(F("ERR: Usage: DIV <N>"));
    }
  } else if (line == "?" || line == "STATUS") {
    Serial.println(F("OK: Measuring..."));
  } else {
    Serial.println(F("Commands:"));
    Serial.println(F("  DIV <N>   Set software divide ratio (>=1)."));
    Serial.println(F("  ?         Show status."));
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { ; }
  Serial.println(F("\nJohnson-Counter Frequency Divider (74HC595 + SN74HC14) — Arduino Mega 2560"));
  Serial.println(F("Type 'DIV <N>' to set ratio, '?' for status."));

  init595();
  setupInterrupts();
}

void loop() {
  // Handle serial input lines
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      parseCommand(line);
      line = "";
    } else {
      line += c;
    }
  }

  // Frequency measurement over a gate time (using prescaled input Q0)
  uint32_t start_us = micros();
  noInterrupts();
  uint32_t start_count = edge_count;
  interrupts();

  while ((uint32_t)(micros() - start_us) < meas_window_us) {
    // spin
  }

  noInterrupts();
  uint32_t end_count = edge_count;
  interrupts();

  uint32_t delta_edges = end_count - start_count; // edges on Q0 in gate time
  float f_q0 = (float)delta_edges * (1000000.0f / (float)meas_window_us);
  float f_in_est = f_q0 * 16.0f; // prescaler is ÷16

  printStatus(f_in_est);

  delay(250);
}
