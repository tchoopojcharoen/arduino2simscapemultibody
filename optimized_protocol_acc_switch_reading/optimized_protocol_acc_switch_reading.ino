#include <Arduino_LSM6DS3.h>

// ===== Frame spec =====
// ^ [ax f32][ay f32][az f32] [SW u8] [CS u8] \n   --> 16 bytes total
// CS = sum of bytes 1..13 (ax,ay,az,SW) mod 256

// ===== Timing: 100 Hz via TCA0 =====
// 16 MHz / 1024 = 15625 Hz timer tick
// Overflow freq ~= 15625 / (PER+1)
// PER=156  -> 15625/157 =  99.52 Hz (safer: slightly under 100)
// PER=155  -> 15625/156 = 100.16 Hz (slightly over 100)
static constexpr uint16_t TCA0_PER_100HZ = 156;  // change to 155 for ~100.16 Hz

volatile bool do_tick = false;

void setup_timer_TCA0()
{
  TCA0.SINGLE.CTRLA = 0;
  TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_NORMAL_gc;
  TCA0.SINGLE.PER   = TCA0_PER_100HZ;   // set overflow period
  TCA0.SINGLE.INTCTRL = TCA_SINGLE_OVF_bm;
  TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1024_gc | TCA_SINGLE_ENABLE_bm;
}

ISR(TCA0_OVF_vect)
{
  do_tick = true;
  TCA0.SINGLE.INTFLAGS = TCA_SINGLE_OVF_bm;
}

// --- checksum over payload bytes ---
static uint8_t checksum8(const uint8_t* p, size_t n) {
  uint16_t s = 0;
  for (size_t i = 0; i < n; ++i) s += p[i];
  return (uint8_t)s;
}

void setup() {
  Serial.begin(57600);                 // 57.6 kbps easily handles 100 Hz
  pinMode(LED_BUILTIN, OUTPUT);

  // Switches on A1, A2, A3 (to GND) with pull-ups
  pinMode(A1, INPUT_PULLUP);
  pinMode(A2, INPUT_PULLUP);
  pinMode(A3, INPUT_PULLUP);

  if (!IMU.begin()) {
    // Blink fast forever if IMU init fails
    while (1) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(100); }
  }

  setup_timer_TCA0();
  interrupts(); // make it explicit
}

void loop() {
  if (!do_tick) return;
  do_tick = false;

  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));  // activity blink

  float ax, ay, az, gx, gy, gz;
  if (IMU.readAcceleration(ax, ay, az) && IMU.readGyroscope(gx, gy, gz)) {
    // Switches (active-low -> pressed=1)
    uint8_t s1 = (digitalRead(A1) == LOW) ? 1 : 0;
    uint8_t s2 = (digitalRead(A2) == LOW) ? 1 : 0;
    uint8_t s3 = (digitalRead(A3) == LOW) ? 1 : 0;
    uint8_t sw = (s1 << 0) | (s2 << 1) | (s3 << 2);

    // Build frame
    uint8_t frame[16];
    frame[0] = '^';
    memcpy(&frame[1],  &ax, 4);   // little-endian float32
    memcpy(&frame[5],  &ay, 4);
    memcpy(&frame[9],  &az, 4);
    frame[13] = sw;
    frame[14] = checksum8(&frame[1], 13);
    frame[15] = '\n';

    Serial.write(frame, sizeof(frame));
  }
}
