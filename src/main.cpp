// meshbox-periph  --  branch carrier-v2, milestone V2-L1 (V2-A.1 + lock L1 dry run)
// One firmware for both carriers, selected by a hardware profile:
//   hw 1 = "MeshtasticDisplay v1.0.0"   hw 2 = "MeshBox Carrier v2 rev C"
//
// New in V2-A (everything else behaves as M4 / e38e0fa):
//   - hardware profile from NVS ("H 1" / "H 2"), or auto-detected when unset ("H 0")
//   - two independent LED strips, each with its own pixel count
//   - per-pin polarity tables for the main expander (0x27) and the button breakout (0x26)
//   - door sensor and breakout buttons as event sources
//   - survives a missing / unpowered I2C bus
// V2-A.1 (2026-11-16): start-up order from Rob's rev C notes (GPIO1/GPIO8 LOW at boot, expander
//   output latches cleared before direction, no chip-side polarity inversion); longer wait for the
//   USB console at boot; "?" now also prints the firmware version and hardware selection.
// V2-L1 (2026-11-17): lock milestone L1 of meshbox-lock-design-v1-2026-11-16.md. Signed open/cancel
//   frames (19 bytes, HMAC-SHA256 truncated to 8) are verified and answered with a signed result.
//   DRY RUN ON EVERY BOARD: no pin is driven; an accepted open prints a line and flashes green.
//   Console: K (status) | K <boxid 8 hex> <secret 64 hex> (provision, counter -> 0) | K T (self-test) | K ERASE.
//   Needs radio firmware L0 (ec7ccc4 or later) on this box: older radios cut frames to 8 bytes.
// V2-L1.1 (2026-12-03): console "S" = full I2C bus scan (0x08-0x77) for v2 board bring-up;
//   lock self-test line reworded (it was exactly 64 bytes and stuck in the USB buffer).
// V2-L1.2 (2026-12-03): console "R" = raw input readout (every input of the active profile with its
//   pin, raw level and whether the firmware reads it as active), for v2 board bring-up. Read-only.
// V2-L1.3 (2026-12-03): "?" reports whether Bluetooth is compiled in. Deployed builds use the
//   platformio environment "deploy" (-D MESHBOX_NO_BLE); the default environment is the bench build.
// V2-B.1 (2026-12-03): button rings. PCA9685 at 0x40, outputs 0-3 = rings 1-4, HIGH = on, totem-pole.
//   Four independent fades. Frame cmd=4: p2 = ring mask (bits 0-3) | p3 = brightness 0-255 |
//   p4 = fade time in 0.1 s (0 = instant) | p5 = mode (0 = hold, 1 = breathe) | p6..7 = secs LE (0 = until changed).
//   Console: L mask bright fade mode [secs]   e.g. "L 1 255 10 0" = ring 1 to full over 1 s; "L 15 0 5 0" = all off.
//   WRITTEN BEFORE ANY BREAKOUT WAS CONNECTED: the logic ran on a host stand-in only, never on a PCA9685.
// V2-B.2 (2026-12-07): LED colour order is a setting. Console "O n": 0 = automatic (v1 profile GRB,
//   v2 profile RGB), 1 = GRB, 2 = RGB. Stored in NVS, applied at once. Reason: the WS2815 strips on
//   the first v2 board showed green for a red command and blue for blue (bench, 2026-12-07) = RGB.
// V2-B.3 (2026-12-07): door input polarity is a setting. Console "D n": 0 = contact closed means shut
//   (default; pin LOW = closed, HIGH = open, as before), 1 = contact closed means open (pin LOW = open).
//   For lock feedback switches wired to DOOR whose sense is the reverse of a door switch. Stored in NVS,
//   applied at once, sends no event when changed. The event on the mesh is unchanged (source 8,
//   state 1 = open, 0 = closed). With D 1 a missing or broken wire reads "closed".
//   WRITTEN BEFORE ANY DOOR SWITCH OR LOCK WAS CONNECTED.
// V2-B.4 (2026-12-10): "R" no longer makes the I2C library print an error line when an expander is
//   absent (it probes the address first and reports NO ANSWER). Display only; no behaviour change.
// V2-W.0 (2026-12-17): Wi-Fi update window, step W0 of pod-wifi-update-window-design-2026-12-17.md.
//   Hotspot + one status page + timeouts ONLY. There is NO firmware upload in this build.
//   Opens only from the console ("W 1"), and only if a password of 12+ characters has been set ("W P ...").
//   Closes: 3 min with nobody connected, 2 min after the last client leaves, 10 min at most, or "W 0".
//   "W T" and "W A" are stored but not acted on until step W3 (power-up and USER triggers).
//   Compile out with -D POD_NO_WIFI. WRITTEN WITHOUT A COMPILER: first build is the first compile.
// V2-W.1 (2026-12-17): step W1. Firmware upload over the window to the spare app slot, then restart into it.
//   *** NO SIGNATURE CHECK IN THIS STEP. *** It exists only to prove the flash path on the bench and is
//   enabled by POD_UNSIGNED_UPLOAD_BENCH below, which step W2 removes. A deploy build refuses to compile with it.
//   Also: one Wi-Fi switch-off call at close (W0 printed un-init errors), trailing spaces tolerated in "W"
//   commands, the browser's icon request answered quietly, running slot shown in "W" and on the page.
// V2-W.2 (2026-12-17): step W2. The window now accepts SIGNED update files only; the unsigned bench switch is gone.
//   An update file is firmware.bin plus a 101-byte trailer made by tools/signfw.py (product tag, build number,
//   ECDSA P-256 signature). The pod writes the firmware to the spare slot as it arrives, holds the trailer back,
//   and only if the signature, product tag and build number all pass does it switch slots. Anything else is
//   refused and the running firmware carries on. FW_BUILD added: a file with a lower build number is refused.
// V2-W.3 (2026-12-17): step W3. The window now opens by itself and from the USER button.
//   Power-up: opens only if the chip reports a genuine power-on, AND the previous run lasted at least "W T"
//   minutes (default 10; one mark is saved to storage that long after start-up and cleared at the next start),
//   AND "W A" is 1, AND a password is set. USER: held for 5 s (after being seen released) opens it at any time.
//   While open, the first pixel of the first strip pulses white unless a pattern is running. "W" and the page
//   say what opened the window; "W" also shows what the last power-on decided (kept across a console restart).
// V2-W.4a (2026-12-17): step W4a, a PROBE. No change to when the window opens or what it accepts.
//   "W" now also shows: whether this run has reached its run-time mark; whether the framework was built with
//   the boot loader's switch-back feature; and the state the boot loader gave the running slot at start-up.
//   If that feature is on, the framework would confirm a new slot before setup() runs, hiding the state; this
//   build takes that step over (verifyRollbackLater), records the state, then confirms the slot itself at once.
// V2-W.4 (2026-12-17): step W4b, the safety net. Probe result: the boot loader puts a slot written by a Wi-Fi
//   update ON TRIAL, and goes back to the previous slot if the pod restarts before the firmware confirms itself.
//   This build confirms only after 60 s of running, with a watchdog on the main loop during that time, so a
//   crash, a freeze or a power cut in the first minute all end on the previous firmware. No upload is accepted
//   during the trial (it would overwrite the firmware being kept as the fallback). "W" and the page show the
//   trial state and whether the other slot holds firmware that failed its trial. Console: backspace now works.
//   POD_TEST_BAD (bench only, own build environments) makes a deliberately bad build to prove all this.
// NOT in V2-A (stubs only): button rings (PCA9685), lock (ADR-11), screen.
//
// Frame (8 bytes): ver=1 | cmd | p2 | p3 | p4 | p5 | p6 | p7
//   cmd=1 play          p2 = strip(2 bits) | pattern(6 bits)   p3..5 = R G B   p6..7 = secs LE
//   cmd=2 stop          p2 = strip selector in the top 2 bits (0 = both)
//   cmd=3 play-to-group p2 as cmd=1   p3..5 = R G B   p6 = secs   p7 = group (0 = all)
//   cmd=0x10 event      p2 = source   p3 = state (door: 1 open / 0 closed; others 0)
//   strip selector (p2 >> 6): 0 = both strips, 1 = strip 1, 2 = strip 2, 3 = both
//   sources: 1-4 buttons, 5 PIR1, 6 PIR2, 7 USER, 8 door
// Patterns: 0 solid, 1 fade, 2 flash, 3 chase, 4 reverse chase, 5 rainbow, 6 twinkle
//
// Console (115200, send on Enter):
//   P pat r g b secs [strip]   C r g b secs [strip]   X   E source [state]
//   N pixels(strip1)   M pixels(strip2, 0 = off)   B brightness   G group   H hw(0 auto,1,2)
//   I  (rescan I2C)    ?  (show config)
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <mbedtls/md.h>
#ifndef MESHBOX_NO_BLE          // deployed builds: -D MESHBOX_NO_BLE  (ADR-11)
#include <NimBLEDevice.h>
#endif
#ifndef POD_NO_WIFI             // Wi-Fi update window; -D POD_NO_WIFI compiles it out
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <mbedtls/pk.h>
#include <esp_task_wdt.h>
#endif

// ---------------- fixed pins (same on both carriers) ----------------
#define LINK_RX_PIN 4
#define LINK_TX_PIN 2
#define LINK_BAUD 115200
#define SDA_PIN 5
#define SCL_PIN 6
#ifndef POD_TEST_BAD
#define FW_VERSION "V2-W.4"
#else                          // BENCH ONLY: deliberately bad builds for the trial test. 1 = crash, 2 = freeze, 10 s after start.
#ifdef MESHBOX_NO_BLE
#error "POD_TEST_BAD must never be in a deploy build."
#endif
#if POD_TEST_BAD == 1
#define FW_VERSION "V2-W.4 POD-TEST-BAD-BUILD crash"
#else
#define FW_VERSION "V2-W.4 POD-TEST-BAD-BUILD freeze"
#endif
#endif
#define FW_BUILD 4             // whole number; raise by one for every build that is signed for pods. A pod refuses an update with a LOWER number.
#define GPIO3_PIN 3            // v1: LED data.  v2: screen backlight (must be LOW at boot).

#define V2_LED1_PIN 1          // v2 LED port 1 (D0). v1: J1 pin 11, bench strip 2 only.
#define V2_LED2_PIN 8          // v2 LED port 2 (D9). v1: J1 pin 8, unused.
#define BOOT_CONSOLE_WAIT_MS 1500

#define MCP_MAIN 0x27
#define MCP_BRK  0x26
#define PCA_RINGS 0x40

// ---------------- behaviour ----------------
#define LED_COUNT_MAX 300
#define DEFAULT_SECS 10
#define EVENT_SECS 4
#define POLL_MS 20
#define DEBOUNCE_READS 3
#define PIR_MIN_GAP_MS 30000UL
#define BTN_MIN_GAP_MS 1000UL
#define DOOR_MIN_GAP_MS 1000UL
#define FRAME_MS 20
#define I2C_REPROBE_MS 5000UL
// Hard brightness ceiling per hardware revision. v2 is deliberately low until WS2815 current
// has been measured against the 5 A fuse (Rob's handoff, risk 12).
#define HARD_CAP_V1 255
#define HARD_CAP_V2 96

#define SRC_PIR1 5
#define SRC_PIR2 6
#define SRC_USER 7
#define SRC_DOOR 8

#define BLE_NAME        "MeshBoxPeriph"
#define SVC_UUID        "7a3e0001-5c1e-4b9a-9d2f-6c0b1e2a3f10"
#define CMD_CHAR_UUID   "7a3e0002-5c1e-4b9a-9d2f-6c0b1e2a3f10"
#define EVT_CHAR_UUID   "7a3e0003-5c1e-4b9a-9d2f-6c0b1e2a3f10"

// ---------------- hardware profiles ----------------
struct InputDef {
  uint8_t addr;        // expander address
  uint8_t port;        // 0 = GPIOA, 1 = GPIOB
  uint8_t bit;
  bool activeHigh;     // level that means "pressed / detected / open"
  uint8_t source;      // event source number
  uint32_t minGapMs;   // rate limit between events
  bool bothEdges;      // door: report open AND close
  const char *name;
};
struct Profile {
  uint8_t hw;
  const char *name;
  int8_t ledPin[2];    // -1 = no such port
  uint8_t hardCap;
  bool backlightOnGpio3;
  const InputDef *inputs;
  uint8_t nInputs;
};

static const InputDef INPUTS_V1[] = {
  {MCP_MAIN, 1, 0, true,  SRC_PIR1, PIR_MIN_GAP_MS,  false, "PIR1"},
  {MCP_MAIN, 1, 1, true,  SRC_PIR2, PIR_MIN_GAP_MS,  false, "PIR2"},
  {MCP_MAIN, 1, 2, true,  SRC_USER, BTN_MIN_GAP_MS,  false, "USER"},
};
static const InputDef INPUTS_V2[] = {
  {MCP_MAIN, 1, 0, true,  SRC_PIR1, PIR_MIN_GAP_MS,  false, "PIR1"},
  {MCP_MAIN, 1, 1, true,  SRC_PIR2, PIR_MIN_GAP_MS,  false, "PIR2"},
  {MCP_MAIN, 1, 2, false, SRC_USER, BTN_MIN_GAP_MS,  false, "USER"},   // v2: pressed = LOW
  {MCP_MAIN, 1, 3, true,  SRC_DOOR, DOOR_MIN_GAP_MS, true,  "DOOR"},   // open = HIGH
  {MCP_BRK,  0, 0, false, 1,        BTN_MIN_GAP_MS,  false, "BTN1"},   // breakout: pressed = LOW
  {MCP_BRK,  0, 1, false, 2,        BTN_MIN_GAP_MS,  false, "BTN2"},
  {MCP_BRK,  0, 2, false, 3,        BTN_MIN_GAP_MS,  false, "BTN3"},
  {MCP_BRK,  0, 3, false, 4,        BTN_MIN_GAP_MS,  false, "BTN4"},
};
// v1: strip 1 on GPIO3 (the carrier's LED header). Strip 2 on GPIO1 exists only for bench
// testing of two-strip code (J1 pin 11 = D0); it is off unless "M n" is set.
static const Profile PROFILE_V1 = {1, "v1 MeshtasticDisplay", {3, 1}, HARD_CAP_V1, false, INPUTS_V1, sizeof(INPUTS_V1) / sizeof(InputDef)};
static const Profile PROFILE_V2 = {2, "v2 Carrier rev C",     {1, 8}, HARD_CAP_V2, true,  INPUTS_V2, sizeof(INPUTS_V2) / sizeof(InputDef)};
static const Profile *prof = &PROFILE_V1;

// ---------------- config (NVS) ----------------
struct Config { uint16_t pixels[2]; uint8_t brightness; uint8_t group; uint8_t hw; uint8_t order; uint8_t door; };   // order: 0 auto, 1 GRB, 2 RGB; door: 0 closed contact = shut, 1 = open
static Config cfg = {{6, 0}, 128, 0, 0, 0, 0};
static Preferences prefs;

static void cfgLoad() {
  prefs.begin("meshbox", true);
  cfg.pixels[0] = prefs.getUShort("pixels", 6);
  cfg.pixels[1] = prefs.getUShort("pixels2", 0);
  cfg.brightness = prefs.getUChar("bright", 128);
  cfg.group = prefs.getUChar("group", 0);
  cfg.hw = prefs.getUChar("hw", 0);
  cfg.order = prefs.getUChar("order", 0);
  cfg.door = prefs.getUChar("door", 0);
  prefs.end();
  if (cfg.pixels[0] == 0 || cfg.pixels[0] > LED_COUNT_MAX) cfg.pixels[0] = 6;
  if (cfg.pixels[1] > LED_COUNT_MAX) cfg.pixels[1] = 0;
  if (cfg.hw > 2) cfg.hw = 0;
  if (cfg.order > 2) cfg.order = 0;
  if (cfg.door > 1) cfg.door = 0;
}
static void cfgSave() {
  prefs.begin("meshbox", false);
  prefs.putUShort("pixels", cfg.pixels[0]);
  prefs.putUShort("pixels2", cfg.pixels[1]);
  prefs.putUChar("bright", cfg.brightness);
  prefs.putUChar("group", cfg.group);
  prefs.putUChar("hw", cfg.hw);
  prefs.putUChar("order", cfg.order);
  prefs.putUChar("door", cfg.door);
  prefs.end();
}

// ---------------- I2C helpers (must never hang on a dead bus) ----------------
static bool mainPresent = false, brkPresent = false, pcaPresent = false;
static bool i2cPresent(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }
static bool mcpRead(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  val = Wire.read(); return true;
}
static bool mcpWrite(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0;
}
static void mcpInit(uint8_t addr) {
  // The expander is NOT reset when the XIAO reboots, so clear anything a previous run left behind.
  mcpWrite(addr, 0x14, 0x00); mcpWrite(addr, 0x15, 0x00);   // OLATA/B = 0 BEFORE direction (lock on GPA4 must never see a stale 1)
  mcpWrite(addr, 0x00, 0xFF); mcpWrite(addr, 0x01, 0xFF);   // IODIRA/B: all inputs (lock on GPA4 stays an input)
  mcpWrite(addr, 0x02, 0x00); mcpWrite(addr, 0x03, 0x00);   // IPOLA/B: no inversion in the chip (polarity comes from the profile)
  mcpWrite(addr, 0x0C, 0x00); mcpWrite(addr, 0x0D, 0x00);   // GPPUA/B: no internal pull-ups (boards have their own)
  if (addr == MCP_BRK) mcpWrite(addr, 0x0A, 0x04);          // IOCON: INT pin open-drain (v2 main board has the pull-up)
}
// ---------------- button rings (PCA9685 on the breakout) ----------------
#define PCA_MODE1 0x00
#define PCA_MODE2 0x01
#define PCA_LED0 0x06            // channel n starts at 0x06 + 4n: ON_L, ON_H, OFF_L, OFF_H
#define PCA_ALL_OFF_H 0xFD
#define PCA_PRESCALE 0xFE
#define PCA_PRESCALE_1KHZ 5      // 25 MHz / (4096 * 1 kHz) - 1
#define RING_COUNT 4
struct Ring {
  uint16_t cur, target, peak;    // 0..65535 linear level
  uint16_t step;                 // level change per tick; 0 = jump
  uint8_t mode;                  // 0 hold, 1 breathe
  uint32_t endAtMs;              // 0 = no time limit
  int16_t lastDuty;              // last duty written to the chip; -1 = unknown
};
static Ring ring[RING_COUNT];

static bool pcaWrite(uint8_t reg, const uint8_t *v, uint8_t n) {
  Wire.beginTransmission(PCA_RINGS); Wire.write(reg); Wire.write(v, n); return Wire.endTransmission() == 0;
}
static bool pcaWrite1(uint8_t reg, uint8_t v) { return pcaWrite(reg, &v, 1); }
// Order matters (Rob's rev C start-up order): everything off, then frequency, then output mode, then wake.
static bool ringsInit() {
  bool ok = pcaWrite1(PCA_ALL_OFF_H, 0x10);            // every output fully off
  ok = ok && pcaWrite1(PCA_MODE1, 0x11);               // sleep (prescale is writable only asleep); keep all-call
  ok = ok && pcaWrite1(PCA_PRESCALE, PCA_PRESCALE_1KHZ);
  ok = ok && pcaWrite1(PCA_MODE2, 0x04);               // totem-pole, not inverted
  ok = ok && pcaWrite1(PCA_MODE1, 0x21);               // wake, register auto-increment, keep all-call (0x70)
  delay(1);                                            // oscillator start-up
  for (int i = 0; i < RING_COUNT; i++) { ring[i] = Ring(); ring[i].lastDuty = -1; }
  Serial.println(ok ? "rings: driver 0x40 initialised, all rings off" : "rings: driver 0x40 did not accept its setup");
  return ok;
}
static uint16_t ringDuty(uint16_t level) { return (uint16_t)(((uint32_t)level * level) >> 20); }   // square law, 0..4095
static bool ringWrite(uint8_t i, uint16_t duty) {
  uint8_t b[4] = {0, 0, (uint8_t)(duty & 0xFF), (uint8_t)(duty >> 8)};
  if (duty == 0) { b[2] = 0; b[3] = 0x10; }            // full off
  else if (duty >= 4095) { b[1] = 0x10; b[2] = 0; b[3] = 0; }   // full on
  return pcaWrite(PCA_LED0 + 4 * i, b, 4);
}
static void ringsCommand(uint8_t mask, uint8_t bright, uint8_t fadeTenths, uint8_t mode, uint16_t secs) {
  if (!pcaPresent) { Serial.println("rings: no driver at 0x40, command ignored"); return; }
  if (mode > 1) { Serial.printf("rings: unknown mode %u\n", mode); return; }
  uint32_t fadeMs = (uint32_t)fadeTenths * 100;
  uint16_t peak = (uint16_t)bright * 257;
  for (int i = 0; i < RING_COUNT; i++) {
    if (!(mask & (1 << i))) continue;
    Ring &r = ring[i];
    uint32_t st = fadeMs ? (65535UL * FRAME_MS) / fadeMs : 0;
    r.step = fadeMs ? (uint16_t)(st ? st : 1) : 0;
    r.peak = peak; r.target = peak; r.mode = (mode == 1 && fadeMs && bright) ? 1 : 0;
    r.endAtMs = secs ? millis() + (uint32_t)secs * 1000UL : 0;
    if (r.endAtMs == 0 && secs) r.endAtMs = 1;
    Serial.printf("ring %d: %s to %u, fade %lu ms, %s\n", i + 1, r.mode ? "breathe" : "level", bright, (unsigned long)fadeMs,
                  secs ? "timed" : "until changed");
  }
}
static void ringsTick() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (!pcaPresent || now - last < FRAME_MS) return;
  last = now;
  for (int i = 0; i < RING_COUNT; i++) {
    Ring &r = ring[i];
    if (r.endAtMs && (int32_t)(now - r.endAtMs) >= 0) { r.endAtMs = 0; r.mode = 0; r.target = 0; Serial.printf("ring %d: time up, fading off\n", i + 1); }
    if (r.cur != r.target) {
      if (r.step == 0) r.cur = r.target;
      else if (r.cur < r.target) r.cur = (r.target - r.cur <= r.step) ? r.target : r.cur + r.step;
      else                       r.cur = (r.cur - r.target <= r.step) ? r.target : r.cur - r.step;
    } else if (r.mode == 1) r.target = (r.target == 0) ? r.peak : 0;      // breathe: turn round at each end
    uint16_t duty = ringDuty(r.cur);
    if ((int16_t)duty == r.lastDuty) continue;
    if (ringWrite(i, duty)) r.lastDuty = (int16_t)duty;
    else { pcaPresent = false; Serial.println("i2c: lost 0x40 (rings)"); return; }   // re-probe will set it up again
  }
}
static void ringsPrint() {
  if (!pcaPresent) { Serial.println("rings: no driver at 0x40"); return; }
  Serial.printf("rings: level now/target (0-255)  1: %u/%u  2: %u/%u  3: %u/%u  4: %u/%u\n",
                ring[0].cur >> 8, ring[0].target >> 8, ring[1].cur >> 8, ring[1].target >> 8,
                ring[2].cur >> 8, ring[2].target >> 8, ring[3].cur >> 8, ring[3].target >> 8);
}

static void i2cProbe(bool verbose) {
  bool m = i2cPresent(MCP_MAIN), b = i2cPresent(MCP_BRK), p = i2cPresent(PCA_RINGS);
  if (m && !mainPresent) mcpInit(MCP_MAIN);
  if (b && !brkPresent) mcpInit(MCP_BRK);
  if (verbose || m != mainPresent || b != brkPresent || p != pcaPresent)
    Serial.printf("i2c: main(0x27)=%s breakout(0x26)=%s rings(0x40)=%s\n", m ? "yes" : "NO", b ? "yes" : "no", p ? "yes" : "no");
  bool pcaNew = p && !pcaPresent;
  mainPresent = m; brkPresent = b; pcaPresent = p;
  if (pcaNew && !ringsInit()) pcaPresent = false;      // set up the ring driver each time it appears
}

// Full bus scan for bring-up. Read-only: an empty write to each address, nothing is configured.
// Blocks the loop while it runs (lights pause): ~0.1 s on a healthy bus, up to ~6 s on a stuck one.
static const char *i2cName(uint8_t a) {
  switch (a) {
    case MCP_MAIN:  return "main expander";
    case MCP_BRK:   return "breakout expander";
    case PCA_RINGS: return "ring driver";
    case 0x70:      return "ring driver all-call";
    case 0x2E:      return "display touch";
    case 0x51:      return "display clock";
    default:        return "UNKNOWN";
  }
}
static void i2cScan() {
  uint32_t t0 = millis(); int found = 0;
  Serial.println("i2c scan 0x08-0x77:");
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (!i2cPresent(a)) continue;
    found++;
    Serial.printf("  0x%02X  %s\n", a, i2cName(a));
  }
  Serial.printf("i2c scan done: %d device(s) in %lu ms%s\n", found, (unsigned long)(millis() - t0),
                found ? "" : "  (none: on a v2 board check that 12 V is connected)");
}

// ---------------- hardware revision ----------------
// NVS "hw" wins when set. When unset, read USER (GPB2 on 0x27) with pull-ups off:
// it idles LOW on v1 (pull-down) and HIGH on v2 (pull-up). Holding USER at boot fools this,
// which is why a real setting exists.
static uint8_t hwDetect() {
  uint8_t gb;
  if (!mainPresent || !mcpRead(MCP_MAIN, 0x13, gb)) return 0;
  return (gb & 0x04) ? 2 : 1;
}
static uint8_t hwSeenAtBoot = 0;
// Report only: safe to call at any time ("?"). Never re-selects the profile.
static void hwPrint() {
#ifndef MESHBOX_NO_BLE
  Serial.printf("firmware: meshbox-periph %s (build %u)  bluetooth: ON (bench build)\n", FW_VERSION, (unsigned)FW_BUILD);
#else
  Serial.printf("firmware: meshbox-periph %s (build %u)  bluetooth: compiled out (deploy build)\n", FW_VERSION, (unsigned)FW_BUILD);
#endif
  Serial.printf("hardware: using %s (setting=%u, detected at boot=%u)%s\n", prof->name, cfg.hw, hwSeenAtBoot,
                (cfg.hw && hwSeenAtBoot && cfg.hw != hwSeenAtBoot) ? "  ** MISMATCH: check 'H' setting or USER button **" : "");
  if (!cfg.hw && !hwSeenAtBoot) Serial.println("hardware: no expander answered at boot, defaulted to v1. Set 'H 2' on a v2 board.");
}
// Boot only: the profile is chosen once and never changed while running.
static void hwSelect() {
  hwSeenAtBoot = hwDetect();
  uint8_t use = cfg.hw ? cfg.hw : (hwSeenAtBoot ? hwSeenAtBoot : 1);
  prof = (use == 2) ? &PROFILE_V2 : &PROFILE_V1;
  hwPrint();
}

// ---------------- strips + pattern engine ----------------
static Adafruit_NeoPixel strips[2] = {
  Adafruit_NeoPixel(LED_COUNT_MAX, -1, NEO_GRB + NEO_KHZ800),
  Adafruit_NeoPixel(LED_COUNT_MAX, -1, NEO_GRB + NEO_KHZ800),
};
static bool stripOn[2] = {false, false};

enum Owner : uint8_t { OWNER_NONE = 0, OWNER_EVENT = 1, OWNER_CMD = 2 };
struct Pattern {
  bool active = false; Owner owner = OWNER_NONE; uint8_t id = 0;
  uint8_t r = 0, g = 0, b = 0; uint32_t endAtMs = 0, lastMs = 0; int32_t step = 0;
};
static Pattern pat[2];
static bool dirty[2] = {false, false};

static uint8_t effBrightness() { return cfg.brightness < prof->hardCap ? cfg.brightness : prof->hardCap; }

// Colour order in force: the setting if given, otherwise by board (v1 bench strips GRB, v2 WS2815 RGB).
static bool orderIsRgb() { return cfg.order ? (cfg.order == 2) : (prof->hw == 2); }
static void stripsSetup() {
  for (int s = 0; s < 2; s++) {
    strips[s].updateType((orderIsRgb() ? NEO_RGB : NEO_GRB) + NEO_KHZ800);
    stripOn[s] = (prof->ledPin[s] >= 0) && (cfg.pixels[s] > 0);
    if (!stripOn[s]) continue;
    strips[s].setPin(prof->ledPin[s]);
    strips[s].updateLength(cfg.pixels[s]);
    strips[s].begin();
    strips[s].setBrightness(effBrightness());
    strips[s].clear(); strips[s].show();
  }
}
static void fillAll(int s, uint8_t r, uint8_t g, uint8_t b) { for (uint16_t i = 0; i < cfg.pixels[s]; i++) strips[s].setPixelColor(i, r, g, b); dirty[s] = true; }
static void clearAll(int s) { strips[s].clear(); dirty[s] = true; }
static uint32_t wheel(uint8_t pos) {
  if (pos < 85)  return Adafruit_NeoPixel::Color(255 - pos * 3, pos * 3, 0);
  if (pos < 170) { pos -= 85; return Adafruit_NeoPixel::Color(0, 255 - pos * 3, pos * 3); }
  pos -= 170;    return Adafruit_NeoPixel::Color(pos * 3, 0, 255 - pos * 3);
}

static void patternStop(uint8_t mask, const char *why) {
  for (int s = 0; s < 2; s++) {
    if (!(mask & (1 << s)) || !stripOn[s]) continue;
    if (pat[s].active) Serial.printf("strip %d stop (%s)\n", s + 1, why);
    pat[s].active = false; pat[s].owner = OWNER_NONE;
    clearAll(s);
  }
}
static void patternStart(uint8_t mask, uint8_t id, uint8_t r, uint8_t g, uint8_t b, uint16_t secs, Owner owner) {
  if (id > 6) { Serial.printf("unknown pattern %u\n", id); return; }
  if (secs == 0) secs = (owner == OWNER_EVENT) ? EVENT_SECS : DEFAULT_SECS;
  for (int s = 0; s < 2; s++) {
    if (!(mask & (1 << s)) || !stripOn[s]) continue;
    if (owner == OWNER_EVENT && pat[s].active) { Serial.printf("strip %d: event suppressed (busy)\n", s + 1); continue; }
    Pattern &p = pat[s];
    p.active = true; p.owner = owner; p.id = id; p.r = r; p.g = g; p.b = b;
    p.endAtMs = millis() + (uint32_t)secs * 1000UL; p.lastMs = 0; p.step = 0;
    clearAll(s);
    Serial.printf("strip %d: pattern %u rgb=%u,%u,%u for %u s (%s)\n", s + 1, id, r, g, b, secs, owner == OWNER_CMD ? "cmd" : "event");
  }
}

static void patternTick(int s) {
  Pattern &p = pat[s];
  if (!stripOn[s] || !p.active) return;
  uint32_t now = millis();
  if ((int32_t)(now - p.endAtMs) >= 0) { patternStop(1 << s, "timer"); return; }
  if (now - p.lastMs < FRAME_MS) return;
  p.lastMs = now;
  uint16_t n = cfg.pixels[s];
  Adafruit_NeoPixel &st = strips[s];
  switch (p.id) {
    case 0: if (p.step == 0) { fillAll(s, p.r, p.g, p.b); p.step = 1; } break;
    case 1: {
      int32_t pos = p.step % 160;
      uint8_t k = (pos < 80) ? (uint8_t)(pos * 255 / 79) : (uint8_t)((159 - pos) * 255 / 79);
      uint32_t c = Adafruit_NeoPixel::Color((p.r * k) / 255, (p.g * k) / 255, (p.b * k) / 255);
      for (uint16_t i = 0; i < n; i++) st.setPixelColor(i, c);
      dirty[s] = true; p.step++; break;
    }
    case 2:
      if (p.step % 12 == 0) fillAll(s, p.r, p.g, p.b);
      else if (p.step % 12 == 6) clearAll(s);
      p.step++; break;
    case 3: case 4: {
      if (p.step % 2 == 0) {
        int32_t k = (p.step / 2) % (2 * n);
        bool on = k < n;
        int32_t idx = on ? k : k - n;
        if (p.id == 4) idx = n - 1 - idx;
        st.setPixelColor(idx, on ? Adafruit_NeoPixel::Color(p.r, p.g, p.b) : 0);
        dirty[s] = true;
      }
      p.step++; break;
    }
    case 5:
      for (uint16_t i = 0; i < n; i++) st.setPixelColor(i, wheel((uint8_t)((i * 256 / n) + p.step * 3)));
      dirty[s] = true; p.step++; break;
    case 6: {
      for (uint16_t i = 0; i < n; i++) {
        uint32_t c = st.getPixelColor(i);
        st.setPixelColor(i, (((c >> 16) & 0xFF) * 220) / 255, (((c >> 8) & 0xFF) * 220) / 255, ((c & 0xFF) * 220) / 255);
      }
      uint16_t ignite = n / 12 + 1;
      for (uint16_t k = 0; k < ignite; k++) if (random(100) < 35) st.setPixelColor(random(n), p.r, p.g, p.b);
      dirty[s] = true; p.step++; break;
    }
  }
}
static void stripsFlush() { for (int s = 0; s < 2; s++) if (stripOn[s] && dirty[s]) { strips[s].show(); dirty[s] = false; } }

// ---------------- link ----------------
HardwareSerial periphLink(1);
static void linkSend(const uint8_t *payload, uint8_t len) {
  uint8_t xr = len; for (uint8_t i = 0; i < len; i++) xr ^= payload[i];
  periphLink.write(0xAA); periphLink.write(len); periphLink.write(payload, len); periphLink.write(xr);
}

// ---------------- reactions to events from OTHER boxes (placeholder mapping) ----------------
static void eventReact(uint8_t source, uint8_t state) {
  const uint8_t BOTH = 3;
  switch (source) {
    case SRC_PIR1: case SRC_PIR2: patternStart(BOTH, 6, 0, 120, 255, EVENT_SECS, OWNER_EVENT); break;
    case SRC_USER:                patternStart(BOTH, 3, 255, 160, 0, EVENT_SECS, OWNER_EVENT); break;
    case 1: patternStart(BOTH, 3, 255, 0, 0, EVENT_SECS, OWNER_EVENT); break;
    case 2: patternStart(BOTH, 3, 0, 255, 0, EVENT_SECS, OWNER_EVENT); break;
    case 3: patternStart(BOTH, 3, 0, 0, 255, EVENT_SECS, OWNER_EVENT); break;
    case 4: patternStart(BOTH, 3, 255, 255, 255, EVENT_SECS, OWNER_EVENT); break;
    case SRC_DOOR: Serial.printf("  remote door %s (no light reaction)\n", state ? "OPEN" : "closed"); break;
    default: Serial.printf("  event from unknown source %u\n", source);
  }
}

// ---------------- lock (ADR-11; design v1 2026-11-16) -- milestone L1: DRY RUN ----------------
// Frame, 19 bytes, little-endian: ver=1 | type | flags/result | box id (4) | counter (4) | mac (8)
// mac = first 8 bytes of HMAC-SHA256(secret, bytes 0..10). Honoured only when it arrives over the radio link.
#define LOCK_FRAME_LEN 19
#define LOCK_CMD_OPEN   0x20
#define LOCK_CMD_RESULT 0x21
#define LOCK_CMD_CANCEL 0x22
#define LOCK_RES_OPENED    1
#define LOCK_RES_CANCELLED 2
#define LOCK_RES_STALE     3

struct LockState { bool provisioned; uint8_t secret[32]; uint32_t boxId; uint32_t lastCtr; uint8_t lastRes; };
static LockState lk = {false, {0}, 0, 0, 0};

static void lockLoad() {
  prefs.begin("meshbox", true);
  lk.provisioned = prefs.isKey("lksecret") && prefs.getBytes("lksecret", lk.secret, 32) == 32;
  lk.boxId = prefs.getUInt("lkboxid", 0);
  lk.lastCtr = prefs.getUInt("lkctr", 0);
  lk.lastRes = prefs.getUChar("lkres", 0);
  prefs.end();
}
static void lockMac(const uint8_t *secret, const uint8_t *body, size_t n, uint8_t out8[8]) {
  uint8_t full[32];
  mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), secret, 32, body, n, full);
  memcpy(out8, full, 8);
}
// Fleet convention: first 12 hex chars of SHA-256 over the secret written as 64 lowercase hex characters.
static void lockFingerprint(const uint8_t *secret, char out13[13]) {
  static const char hx[] = "0123456789abcdef";
  char hex[64]; for (int i = 0; i < 32; i++) { hex[2 * i] = hx[secret[i] >> 4]; hex[2 * i + 1] = hx[secret[i] & 15]; }
  uint8_t d[32];
  mbedtls_md(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), (const uint8_t *)hex, 64, d);
  for (int i = 0; i < 6; i++) { out13[2 * i] = hx[d[i] >> 4]; out13[2 * i + 1] = hx[d[i] & 15]; }
  out13[12] = 0;
}
static bool lockEq(const uint8_t *a, const uint8_t *b, size_t n) { uint8_t d = 0; for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i]; return d == 0; }

static void lockPrint() {
  if (!lk.provisioned) { Serial.println("lock: not provisioned (L1 dry run)"); return; }
  char fp[13]; lockFingerprint(lk.secret, fp);
  Serial.printf("lock: provisioned box=!%08lx fingerprint=%s last counter=%lu last result=%u (L1 dry run, no pin driven)\n",
                (unsigned long)lk.boxId, fp, (unsigned long)lk.lastCtr, lk.lastRes);
}
static void lockSendResult(uint8_t res, uint32_t ctr) {
  uint8_t f[LOCK_FRAME_LEN] = {1, LOCK_CMD_RESULT, res};
  memcpy(f + 3, &lk.boxId, 4); memcpy(f + 7, &ctr, 4);      // ESP32 is little-endian
  lockMac(lk.secret, f, 11, f + 11);
  linkSend(f, LOCK_FRAME_LEN);
  Serial.printf("lock: result %u for counter %lu -> link\n", res, (unsigned long)ctr);
}
static void lockPulse() {
  // L1: nothing is driven on any board. The real pulse (expander 0x27 GPA4, v2 only) is milestone L3.
  Serial.println("lock: OPEN accepted -> DRY RUN, no pin driven");
  patternStart(3, 2, 0, 255, 0, 3, OWNER_CMD);               // green flash as the visible stand-in
}
static void lockHandle(const uint8_t *f, size_t n, bool fromLink) {
  if (!fromLink) { Serial.println("  lock frame refused: only accepted from the radio link"); return; }
  if (n != LOCK_FRAME_LEN) { Serial.printf("  lock frame ignored: %d bytes, need %d (is this box's radio on L0?)\n", (int)n, LOCK_FRAME_LEN); return; }
  if (!lk.provisioned) { Serial.println("  lock frame ignored: no secret provisioned"); return; }
  uint8_t mac[8]; lockMac(lk.secret, f, 11, mac);
  uint32_t id, ctr; memcpy(&id, f + 3, 4); memcpy(&ctr, f + 7, 4);
  if (!lockEq(mac, f + 11, 8) || id != lk.boxId) { Serial.println("  lock frame ignored: bad signature or box id (no reply sent)"); return; }
  if (ctr == lk.lastCtr && lk.lastRes) {                      // retry of the command already acted on: answer again, do nothing
    Serial.printf("  lock: repeat of counter %lu, resending result\n", (unsigned long)ctr);
    lockSendResult(lk.lastRes, ctr); return;
  }
  if (ctr <= lk.lastCtr) {
    Serial.printf("  lock: stale counter %lu (last accepted %lu), nothing done\n", (unsigned long)ctr, (unsigned long)lk.lastCtr);
    lockSendResult(LOCK_RES_STALE, ctr); return;
  }
  uint8_t res = (f[1] == LOCK_CMD_OPEN) ? LOCK_RES_OPENED : LOCK_RES_CANCELLED;
  lk.lastCtr = ctr; lk.lastRes = res;
  prefs.begin("meshbox", false); prefs.putUInt("lkctr", ctr); prefs.putUChar("lkres", res); prefs.end();   // stored BEFORE acting
  if (res == LOCK_RES_OPENED) lockPulse();
  else Serial.printf("lock: CANCEL accepted, counter now %lu\n", (unsigned long)ctr);
  lockSendResult(res, ctr);
}
static int hexNib(char c) { if (c >= '0' && c <= '9') return c - '0'; c |= 0x20; return (c >= 'a' && c <= 'f') ? c - 'a' + 10 : -1; }
// Known-answer test with the DUMMY secret 00..1f from the design document. Touches no stored state.
static void lockSelfTest() {
  uint8_t sec[32]; for (int i = 0; i < 32; i++) sec[i] = i;
  const uint8_t body[11] = {0x01, 0x20, 0x00, 0x10, 0xfb, 0x16, 0x97, 0x7b, 0x69, 0xfb, 0x6a};
  const uint8_t want[8] = {0x1e, 0x5d, 0x52, 0x75, 0xa4, 0x14, 0xaa, 0xc9};
  uint8_t mac[8]; lockMac(sec, body, 11, mac);
  char fp[13]; lockFingerprint(sec, fp);
  bool ok1 = lockEq(mac, want, 8), ok2 = strcmp(fp, "6c86c6aac5fb") == 0;
  Serial.printf("lock self-test: sig %s, fingerprint %s (%s)\n", ok1 ? "PASS" : "FAIL", ok2 ? "PASS" : "FAIL", fp);
}
// K | K T | K ERASE | K <boxid 8 hex> <secret 64 hex>
static void lockConsole(const char *t) {
  while (*t == ' ') t++;
  if (*t == 0) { lockPrint(); return; }
  if ((t[0] | 0x20) == 't' && t[1] == 0) { lockSelfTest(); return; }
  if (strcasecmp(t, "ERASE") == 0) {
    prefs.begin("meshbox", false); prefs.remove("lksecret"); prefs.remove("lkboxid"); prefs.remove("lkctr"); prefs.remove("lkres"); prefs.end();
    memset(&lk, 0, sizeof(lk)); Serial.println("lock: secret erased"); lockPrint(); return;
  }
  if (strlen(t) != 8 + 1 + 64 || t[8] != ' ') { Serial.println("lock: use  K <boxid 8 hex> <secret 64 hex>  |  K  |  K T  |  K ERASE"); return; }
  uint32_t id = 0; uint8_t sec[32];
  for (int i = 0; i < 8; i++) { int v = hexNib(t[i]); if (v < 0) { Serial.println("lock: box id is not hex"); return; } id = (id << 4) | v; }
  for (int i = 0; i < 32; i++) { int a = hexNib(t[9 + 2 * i]), b = hexNib(t[10 + 2 * i]); if (a < 0 || b < 0) { Serial.println("lock: secret is not hex"); return; } sec[i] = (a << 4) | b; }
  memcpy(lk.secret, sec, 32); lk.boxId = id; lk.lastCtr = 0; lk.lastRes = 0; lk.provisioned = true;
  prefs.begin("meshbox", false);
  prefs.putBytes("lksecret", lk.secret, 32); prefs.putUInt("lkboxid", id); prefs.putUInt("lkctr", 0); prefs.putUChar("lkres", 0);
  prefs.end();
  Serial.println("lock: provisioned, counter reset to 0"); lockPrint();
}

// ---------------- frame handling (all transports) ----------------
static uint8_t stripMask(uint8_t p2) { uint8_t sel = p2 >> 6; return (sel == 1) ? 1 : (sel == 2) ? 2 : 3; }

static void handleFrame(const uint8_t *f, size_t n, const char *src) {
  Serial.printf("frame from %s: %d bytes\n", src, (int)n);
  if (n < 8 || f[0] != 1) { Serial.println("  ignored (len/ver)"); return; }
  switch (f[1]) {
    case 1:  patternStart(stripMask(f[2]), f[2] & 0x3F, f[3], f[4], f[5], f[6] | (f[7] << 8), OWNER_CMD); break;
    case 2:  patternStop(stripMask(f[2]), "cmd=2"); break;
    case 3:
      if (f[7] == 0 || f[7] == cfg.group) patternStart(stripMask(f[2]), f[2] & 0x3F, f[3], f[4], f[5], f[6], OWNER_CMD);
      else Serial.printf("  group %u != mine (%u), ignored\n", f[7], cfg.group);
      break;
    case 4:  ringsCommand(f[2] & 0x0F, f[3], f[4], f[5], f[6] | (f[7] << 8)); break;
    case 0x10: Serial.printf("  event source=%u state=%u\n", f[2], f[3]); eventReact(f[2], f[3]); break;
    case LOCK_CMD_OPEN: case LOCK_CMD_CANCEL: lockHandle(f, n, strcmp(src, "link") == 0); break;
    case LOCK_CMD_RESULT: Serial.println("  lock result from another box (ignored)"); break;
    default:   Serial.printf("  unknown cmd %u\n", f[1]);
  }
}

static void pollLink() {
  static uint8_t st = 0, len = 0, idx = 0, xr = 0; static uint8_t buf[32];
  while (periphLink.available()) {
    uint8_t c = periphLink.read();
    switch (st) {
      case 0: if (c == 0xAA) st = 1; break;
      case 1: if (c == 0 || c > sizeof(buf)) { st = 0; break; } len = c; idx = 0; xr = c; st = 2; break;
      case 2: buf[idx++] = c; xr ^= c; if (idx == len) st = 3; break;
      case 3: if (c == xr) handleFrame(buf, len, "link"); else Serial.println("link: bad checksum"); st = 0; break;
    }
  }
}

// ---------------- inputs ----------------
#define MAX_INPUTS 12
struct InputState { uint8_t stableCount; bool active; bool known; uint32_t lastEventMs; };
static InputState inState[MAX_INPUTS];
// Level that counts as active for this input. The door's sense can be reversed by the "D" setting.
static bool inputActiveLevel(const InputDef &d) { return (d.source == SRC_DOOR && cfg.door) ? !d.activeHigh : d.activeHigh; }
// Forget the door's last state so the next poll adopts the current one without sending an event.
static void doorRebaseline() {
  for (uint8_t i = 0; i < prof->nInputs && i < MAX_INPUTS; i++)
    if (prof->inputs[i].source == SRC_DOOR) { inState[i].known = false; inState[i].stableCount = 0; }
}
#ifndef MESHBOX_NO_BLE
static NimBLECharacteristic *evtChar = nullptr;
#endif

static void emitEvent(uint8_t source, uint8_t state) {
  uint8_t f[8] = {1, 0x10, source, state, 0, 0, 0, 0};
  linkSend(f, 8);
#ifndef MESHBOX_NO_BLE
  if (evtChar) { evtChar->setValue(f, 8); evtChar->notify(); }
#endif
  Serial.printf("EVENT source=%u state=%u -> link\n", source, state);
}

static void pollInputs() {
  static uint32_t lastPoll = 0, lastProbe = 0;
  uint32_t now = millis();
  if (now - lastProbe >= I2C_REPROBE_MS) { lastProbe = now; i2cProbe(false); }
  if (now - lastPoll < POLL_MS) return;
  lastPoll = now;

  // one read per expander port actually used
  uint8_t val[2][2]; bool ok[2][2] = {{false, false}, {false, false}};
  auto slot = [](uint8_t addr) { return addr == MCP_MAIN ? 0 : 1; };
  for (uint8_t i = 0; i < prof->nInputs; i++) {
    const InputDef &d = prof->inputs[i];
    int a = slot(d.addr);
    bool present = (d.addr == MCP_MAIN) ? mainPresent : brkPresent;
    if (present && !ok[a][d.port]) {
      uint8_t v;
      if (mcpRead(d.addr, d.port ? 0x13 : 0x12, v)) { val[a][d.port] = v; ok[a][d.port] = true; }
      else { if (d.addr == MCP_MAIN) mainPresent = false; else brkPresent = false; Serial.printf("i2c: lost 0x%02X\n", d.addr); }
    }
  }
  for (uint8_t i = 0; i < prof->nInputs && i < MAX_INPUTS; i++) {
    const InputDef &d = prof->inputs[i];
    int a = slot(d.addr);
    if (!ok[a][d.port]) continue;
    bool level = (val[a][d.port] >> d.bit) & 1;
    bool active = (level == inputActiveLevel(d));
    InputState &s = inState[i];
    if (!s.known) { s.known = true; s.active = active; s.stableCount = 0; continue; }   // adopt the boot state silently
    if (active != s.active) { if (++s.stableCount < DEBOUNCE_READS) continue; }
    else { s.stableCount = 0; continue; }
    s.stableCount = 0; s.active = active;
    Serial.printf("%s %s\n", d.name, active ? "ACTIVE" : "idle");
    if (active || d.bothEdges) {
      if (s.lastEventMs == 0 || now - s.lastEventMs >= d.minGapMs) { s.lastEventMs = now; emitEvent(d.source, d.bothEdges ? (active ? 1 : 0) : 0); }
      else Serial.printf("  %s rate-limited\n", d.name);
    }
  }
}

// Raw readout for bring-up. Read-only: reads the two port registers of each expander, changes nothing,
// and does not touch the debounce state or send events.
static void inputsPrint() {
  Serial.printf("inputs, profile %s:\n", prof->name);
  const uint8_t addrs[2] = {MCP_MAIN, MCP_BRK};
  uint8_t val[2][2] = {{0, 0}, {0, 0}}; bool ok[2] = {false, false};
  for (int a = 0; a < 2; a++) {
    bool used = (a == 0);
    for (uint8_t i = 0; i < prof->nInputs; i++) if (prof->inputs[i].addr == addrs[a]) used = true;
    if (!used) continue;
    ok[a] = i2cPresent(addrs[a]) && mcpRead(addrs[a], 0x12, val[a][0]) && mcpRead(addrs[a], 0x13, val[a][1]);
    if (ok[a]) Serial.printf("  0x%02X  port A = 0x%02X  port B = 0x%02X\n", addrs[a], val[a][0], val[a][1]);
    else       Serial.printf("  0x%02X  NO ANSWER\n", addrs[a]);
  }
  for (uint8_t i = 0; i < prof->nInputs; i++) {
    const InputDef &d = prof->inputs[i];
    int a = (d.addr == MCP_MAIN) ? 0 : 1;
    if (!ok[a]) { Serial.printf("  %-5s 0x%02X GP%c%u  not readable\n", d.name, d.addr, d.port ? 'B' : 'A', d.bit); continue; }
    bool level = (val[a][d.port] >> d.bit) & 1;
    Serial.printf("  %-5s 0x%02X GP%c%u  raw %-4s -> %-6s (active when %s)\n", d.name, d.addr, d.port ? 'B' : 'A', d.bit,
                  level ? "HIGH" : "LOW", (level == inputActiveLevel(d)) ? "ACTIVE" : "idle", inputActiveLevel(d) ? "HIGH" : "LOW");
    if (d.source == SRC_DOOR) Serial.printf("        door reads %s (setting D=%u: contact closed = %s)\n",
                  (level == inputActiveLevel(d)) ? "OPEN" : "closed", cfg.door, cfg.door ? "open" : "shut");
  }
  if (prof->hw == 2 && ok[0]) {   // v2 signals that are wired but not polled as inputs yet
    Serial.printf("  (not polled) breakout INT GPA0 raw %s | touch INT GPB4 raw %s | lock GPA4 raw %s (pin is an input)\n",
                  (val[0][0] & 0x01) ? "HIGH" : "LOW", (val[0][1] & 0x10) ? "HIGH" : "LOW", (val[0][0] & 0x10) ? "HIGH" : "LOW");
  }
  Serial.println("inputs done");
}

// ---------------- BLE (bench only) ----------------
static volatile bool blePending = false;
static uint8_t bleFrame[8];
static volatile uint8_t bleLen = 0;
#ifndef MESHBOX_NO_BLE
class CmdCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c) override {
    std::string v = c->getValue(); if (blePending) return;
    size_t n = v.size() > 8 ? 8 : v.size(); memcpy(bleFrame, v.data(), n); bleLen = n; blePending = true;
  }
};
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *) override    { Serial.println("BLE: central connected"); }
  void onDisconnect(NimBLEServer *) override { Serial.println("BLE: central disconnected, advertising"); NimBLEDevice::startAdvertising(); }
};
static void bleSetup() {
  NimBLEDevice::init(BLE_NAME);
  NimBLEServer *srv = NimBLEDevice::createServer(); srv->setCallbacks(new ServerCallbacks());
  NimBLEService *svc = srv->createService(SVC_UUID);
  NimBLECharacteristic *cmd = svc->createCharacteristic(CMD_CHAR_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  cmd->setCallbacks(new CmdCallbacks());
  evtChar = svc->createCharacteristic(EVT_CHAR_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->addServiceUUID(SVC_UUID); adv->setScanResponse(true); adv->start();
}
#else
static void bleSetup() {}
#endif

// ---------------- Wi-Fi update window (step W4: hotspot, status page, SIGNED updates only, power-up and USER triggers, trial after an update) ----------------
#ifndef POD_NO_WIFI
#define WW_NOCLIENT_MS    180000UL   // close if nobody has connected
#define WW_AFTERCLIENT_MS 120000UL   // close this long after the last client leaves
#define WW_HARD_MS        600000UL   // close whatever is happening
#define WW_USER_HOLD_MS   5000UL     // USER held this long opens the window
static WebServer wwServer(80);
static struct { bool open; uint32_t openedMs; uint32_t lastClientMs; bool hadClient; uint8_t stations; char lastClose[28];
                bool uploading; bool uploadOk; uint32_t uploadBytes; uint32_t restartAt; char uploadErr[72]; uint32_t newBuild; char openedBy[12]; } ww = {false, 0, 0, false, 0, "never opened", false, false, 0, 0, "", 0, ""};
static const char *wwSlot() { const esp_partition_t *p = esp_ota_get_running_partition(); return p ? p->label : "?"; }
static char wwPass[64] = "";
static uint8_t wwTrunMin = 10, wwAuto = 1;
static bool wwPrevRan = false;                 // the run before this one reached "W T" minutes
static bool wwMarked = false;                  // this run has reached "W T" minutes and saved its mark
// Trial after an update. The boot loader marks a slot written by a Wi-Fi update as "pending verify" and, if the
// pod restarts while it is still in that state, goes back to the previous slot. The framework would confirm the
// slot before setup() runs; this tells it not to, so the firmware has to earn the confirmation (wwBackground).
extern "C" bool verifyRollbackLater() { return true; }
#define WW_TRIAL_MS 60000UL      // a new firmware confirms itself after running this long
#define WW_TRIAL_WDT_S 8         // main loop silent this long during the trial = failed start
static bool wwTrial = false;
static char wwSlotAtBoot[40] = "not read";
static const char *wwSlotStateName(char *buf, size_t n) {
  esp_ota_img_states_t st;
  esp_err_t e = esp_ota_get_state_partition(esp_ota_get_running_partition(), &st);
  if (e != ESP_OK) { snprintf(buf, n, "no state recorded (code 0x%x)", (unsigned)e); return buf; }
  switch (st) {
    case ESP_OTA_IMG_NEW:            return "new";
    case ESP_OTA_IMG_PENDING_VERIFY: return "on trial (pending verify)";
    case ESP_OTA_IMG_VALID:          return "confirmed good (valid)";
    case ESP_OTA_IMG_INVALID:        return "marked bad (invalid)";
    case ESP_OTA_IMG_ABORTED:        return "abandoned (aborted)";
    case ESP_OTA_IMG_UNDEFINED:      return "undefined";
    default: snprintf(buf, n, "state %d", (int)st); return buf;
  }
}
static char wwBootNote[72] = "not checked yet";
// What the last genuine power-on decided. Kept in memory that survives a restart but not a power cut, so it can
// still be read after opening the USB console (which restarts the periph).
RTC_NOINIT_ATTR static struct { uint32_t magic; char text[72]; } wwLastPowerOn;
#define WW_RTC_MAGIC 0x57573033UL
static const char *wwResetName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "low-voltage reset";
    case ESP_RST_DEEPSLEEP: return "wake from sleep";
    case ESP_RST_EXT:      return "reset pin";
    default:               return "other restart";
  }
}

static void wwSsid(char *out, size_t n) { uint64_t m = ESP.getEfuseMac(); snprintf(out, n, "pod-%02x%02x", (uint8_t)(m >> 32), (uint8_t)(m >> 40)); }
static void wwFingerprint(char *out) {   // first 12 hex of SHA-256 of the password; never the password itself
  uint8_t d[32];
  mbedtls_md(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), (const uint8_t *)wwPass, strlen(wwPass), d);
  for (int i = 0; i < 6; i++) sprintf(out + 2 * i, "%02x", d[i]);
}
static void wwLoad() {
  prefs.begin("meshbox", true);
  String p = prefs.getString("wpass", "");
  wwTrunMin = prefs.getUChar("wtrun", 10);
  wwAuto = prefs.getUChar("wauto", 1);
  wwPrevRan = prefs.getUChar("wran", 0) != 0;
  prefs.end();
  strlcpy(wwPass, p.c_str(), sizeof(wwPass));
  if (wwPrevRan) { prefs.begin("meshbox", false); prefs.putUChar("wran", 0); prefs.end(); }   // the mark is used once
}
static void wwPrint() {
  char fp[13] = "-"; if (wwPass[0]) wwFingerprint(fp);
  char ssid[16]; wwSsid(ssid, sizeof(ssid));
  Serial.printf("wifi: window %s, name %s, password %s (fingerprint %s)\n", ww.open ? "OPEN" : "shut", ssid, wwPass[0] ? "set" : "NOT SET", fp);
  if (ww.open) Serial.printf("wifi: opened by %s, %lu s ago\n", ww.openedBy, (unsigned long)((millis() - ww.openedMs) / 1000));
  Serial.printf("wifi: open on power-up=%s, previous run needed=%u min, last close: %s\n", wwAuto ? "yes" : "no", wwTrunMin, ww.lastClose);
  Serial.printf("wifi: this start: %s\n", wwBootNote);
  Serial.printf("wifi: last power-on: %s\n", wwLastPowerOn.magic == WW_RTC_MAGIC ? wwLastPowerOn.text : "not recorded");
  Serial.printf("wifi: this run has reached its %u-min mark: %s (up %lu s)\n", wwTrunMin, wwMarked ? "yes" : "no", (unsigned long)(millis() / 1000));
  {
    char b[40];
#ifdef CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    const char *bl = "built in";
#else
    const char *bl = "NOT built in";
#endif
#ifdef CONFIG_APP_ROLLBACK_ENABLE
    const char *ap = "built in";
#else
    const char *ap = "NOT built in";
#endif
    Serial.printf("update: slot %s state at start-up: %s; now: %s (boot loader switch-back %s, framework side %s)\n", wwSlot(), wwSlotAtBoot, wwSlotStateName(b, sizeof(b)), bl, ap);
    if (wwTrial) Serial.printf("update: this firmware is ON TRIAL for another %ld s; a restart before then goes back to the previous firmware\n", (long)((WW_TRIAL_MS - millis()) / 1000) + 1);
    const esp_partition_t *bad = esp_ota_get_last_invalid_partition();
    if (bad) Serial.printf("update: slot %s holds firmware that FAILED its trial; the pod went back to this one\n", bad->label);
  }
  Serial.printf("wifi: running from slot %s, build %u. Updates: signed files only, build %u or higher.\n", wwSlot(), (unsigned)FW_BUILD, (unsigned)FW_BUILD);
}
static void wwPage() {
  char ssid[16]; wwSsid(ssid, sizeof(ssid));
  String h = F("<!doctype html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><title>Pod</title></head><body style='font-family:sans-serif;margin:2em'>");
  h += "<h2>Pod " + String(ssid) + "</h2>";
  h += "<p>Periph firmware: <b>" FW_VERSION "</b>, build " + String((unsigned)FW_BUILD) + "</p>";
  h += "<p>Board: " + String(prof->name) + "</p>";
  h += "<p>Running from slot: " + String(wwSlot()) + "</p>";
  h += "<p>Update window opened by " + String(ww.openedBy) + ", " + String((millis() - ww.openedMs) / 1000) + " s ago.</p>";
  if (wwTrial) h += "<p><b>This firmware is on trial after an update. Uploads are refused until it has run for a minute.</b></p>";
  { const esp_partition_t *bad = esp_ota_get_last_invalid_partition(); if (bad) h += "<p><b>The last update failed its trial and the pod went back to this firmware.</b></p>"; }
  h += "<p>This pod accepts only signed pod update files, build " + String((unsigned)FW_BUILD) + " or higher.</p>";
  h += "<form method='POST' action='/update' enctype='multipart/form-data'><p><input type='file' name='fw'></p><p><input type='submit' value='Upload and restart'></p></form></body></html>";
  wwServer.sendHeader("Cache-Control", "no-store");
  wwServer.send(200, "text/html", h);
}
// Signed updates. A pod update file is firmware.bin with a 101-byte trailer added by tools/signfw.py:
//   product tag (16) | build number (4, low byte first) | signature length (1) | signature (72, zero padded) | "PODSIG01" (8)
// The signature is ECDSA P-256 over the SHA-256 of everything before the signature-length byte
// (the firmware, the product tag and the build number). The public key below can only CHECK a signature;
// the private key that makes one is never in this file, this repository or the pod.
#define WW_PRODUCT "TU-POD-PERIPH"
#define WW_TRAILER 101
static const char WW_PUBKEY[] =
  "-----BEGIN PUBLIC KEY-----\n"
  "MFkwEwYHKoZIzj0CAQYIKoZIzj0DAQcDQgAE5LQUYCBrpbzGZJVnB1zO2k/glIKs\n"
  "C8FPbZWzwcLRxMKc+eoBtlSa1nQbuYnt05d0Ze5kx8tytfeKkrPj9Uq7Lg==\n"
  "-----END PUBLIC KEY-----\n";
static uint8_t wwTail[WW_TRAILER]; static size_t wwTailLen = 0;
static mbedtls_md_context_t wwSha; static bool wwShaLive = false;
static void wwShaStop() { if (wwShaLive) { mbedtls_md_free(&wwSha); wwShaLive = false; } }
static void wwFail(const char *why) { if (!ww.uploadErr[0]) strlcpy(ww.uploadErr, why, sizeof(ww.uploadErr)); }   // first reason wins
// Firmware bytes: add to the running hash and write to the spare app slot. The running firmware is not touched.
static void wwEmit(const uint8_t *p, size_t n) {
  if (!n || ww.uploadErr[0]) return;
  mbedtls_md_update(&wwSha, p, n);
  if (Update.write((uint8_t *)p, n) != n) wwFail(Update.errorString()); else ww.uploadBytes += n;
}
// Always keep the newest WW_TRAILER bytes back in wwTail; pass everything older on as firmware.
static void wwFeed(const uint8_t *buf, size_t n) {
  if (wwTailLen + n <= WW_TRAILER) { memcpy(wwTail + wwTailLen, buf, n); wwTailLen += n; return; }
  size_t rel = wwTailLen + n - WW_TRAILER;                  // bytes now known not to be trailer
  size_t fromTail = rel < wwTailLen ? rel : wwTailLen;
  if (fromTail) { wwEmit(wwTail, fromTail); memmove(wwTail, wwTail + fromTail, wwTailLen - fromTail); wwTailLen -= fromTail; }
  size_t fromBuf = rel - fromTail;
  wwEmit(buf, fromBuf);
  memcpy(wwTail + wwTailLen, buf + fromBuf, n - fromBuf); wwTailLen += n - fromBuf;
}
// Called once the whole file is in. True only if marker, signature, product tag and build number all pass.
static bool wwCheckTrailer() {
  if (wwTailLen < WW_TRAILER || memcmp(wwTail + 93, "PODSIG01", 8) != 0) { wwFail("not a signed pod update file"); return false; }
  uint8_t sl = wwTail[20];
  if (sl < 8 || sl > 72) { wwFail("not a signed pod update file"); return false; }
  uint8_t digest[32];
  mbedtls_md_update(&wwSha, wwTail, 20);                    // product tag and build number are signed too
  mbedtls_md_finish(&wwSha, digest);
  mbedtls_pk_context pk; mbedtls_pk_init(&pk);
  bool keyOk = mbedtls_pk_parse_public_key(&pk, (const unsigned char *)WW_PUBKEY, sizeof(WW_PUBKEY)) == 0;
  bool sigOk = keyOk && mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, digest, sizeof(digest), wwTail + 21, sl) == 0;
  mbedtls_pk_free(&pk);
  if (!keyOk) { wwFail("the update key inside this firmware is unreadable"); return false; }
  if (!sigOk) { wwFail("signature does not match"); return false; }
  char tag[16]; memset(tag, 0, sizeof(tag)); strlcpy(tag, WW_PRODUCT, sizeof(tag));
  if (memcmp(wwTail, tag, 16) != 0) { wwFail("signed for a different product"); return false; }
  uint32_t b = (uint32_t)wwTail[16] | ((uint32_t)wwTail[17] << 8) | ((uint32_t)wwTail[18] << 16) | ((uint32_t)wwTail[19] << 24);
  if (b < FW_BUILD) { char m[72]; snprintf(m, sizeof(m), "older build (%lu) than the one running (%u)", (unsigned long)b, (unsigned)FW_BUILD); wwFail(m); return false; }
  ww.newBuild = b;
  return true;
}
static void wwUploadChunk() {
  HTTPUpload &up = wwServer.upload();
  if (up.status == UPLOAD_FILE_START) {
    ww.uploading = true; ww.uploadOk = false; ww.uploadBytes = 0; ww.uploadErr[0] = 0; ww.newBuild = 0; wwTailLen = 0;
    Serial.printf("wifi: upload started (%s), running slot %s\n", up.filename.c_str(), wwSlot());
    wwShaStop(); mbedtls_md_init(&wwSha); wwShaLive = true;
    if (wwTrial) wwFail("this firmware is still on trial after an update; try again in a minute");
    else if (mbedtls_md_setup(&wwSha, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 0) != 0 || mbedtls_md_starts(&wwSha) != 0) wwFail("could not start the hash");
    else if (!Update.begin(UPDATE_SIZE_UNKNOWN)) wwFail(Update.errorString());
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!ww.uploadErr[0]) wwFeed(up.buf, up.currentSize);
  } else if (up.status == UPLOAD_FILE_END) {
    // Update.end() is the step that marks the spare slot as the one to start from. It runs ONLY after the checks pass.
    if (!ww.uploadErr[0] && wwCheckTrailer()) {
      if (Update.end(true)) ww.uploadOk = true;               // true = accept the size received
      else wwFail(Update.errorString());
    }
    if (!ww.uploadOk) Update.abort();
    wwShaStop(); ww.uploading = false;
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort(); wwShaStop(); ww.uploading = false; ww.uploadErr[0] = 0; wwFail("upload aborted");
  }
}
static void wwUploadDone() {
  wwServer.sendHeader("Cache-Control", "no-store");
  if (ww.uploadOk) {
    Serial.printf("wifi: upload complete, signature good, build %lu, %lu bytes written to the spare slot; restarting into it\n", (unsigned long)ww.newBuild, (unsigned long)ww.uploadBytes);
    wwServer.send(200, "text/plain", "OK: signature good, build " + String(ww.newBuild) + ", " + String(ww.uploadBytes) + " bytes written. The pod is restarting into the new firmware.\n");
    ww.restartAt = millis() + 1500;
  } else {
    Serial.printf("wifi: upload REFUSED after %lu bytes: %s. Running firmware unchanged.\n", (unsigned long)ww.uploadBytes, ww.uploadErr[0] ? ww.uploadErr : "no file received");
    wwServer.send(400, "text/plain", "REFUSED: " + String(ww.uploadErr[0] ? ww.uploadErr : "no file received") + ". The running firmware is unchanged.\n");
  }
}
static void wwSetup() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  wwServer.on("/", wwPage);
  wwServer.on("/favicon.ico", []() { wwServer.send(204, "text/plain", ""); });
  wwServer.on("/update", HTTP_POST, wwUploadDone, wwUploadChunk);
  wwServer.onNotFound([]() { wwServer.send(404, "text/plain", "not found"); });
}
// Indicator: while the window is open the first pixel of the first working strip pulses white (2.4 s cycle).
// A running pattern owns the strip, so the pulse waits for it to finish.
static void wwPixel(bool on) {
  static uint32_t last = 0; static bool lit = false;
  int s = stripOn[0] ? 0 : (stripOn[1] ? 1 : -1);
  if (s < 0 || pat[s].active) { lit = false; return; }
  if (!on) { if (lit) { strips[s].setPixelColor(0, 0); dirty[s] = true; lit = false; } return; }
  uint32_t now = millis();
  if (now - last < 40) return;
  last = now;
  uint32_t ph = now % 2400UL;
  uint8_t k = (uint8_t)(4 + (ph < 1200 ? ph : 2400 - ph) * 90 / 1200);
  strips[s].setPixelColor(0, k, k, k); dirty[s] = true; lit = true;
}
static void wwClose(const char *why) {
  if (!ww.open) return;
  wwServer.stop();
  WiFi.mode(WIFI_OFF);            // one switch-off call (W0 used two and the Wi-Fi library printed un-init errors)
  ww.open = false;
  wwPixel(false);
  strlcpy(ww.lastClose, why, sizeof(ww.lastClose));
  Serial.printf("wifi: window CLOSED (%s) after %lu s\n", why, (unsigned long)((millis() - ww.openedMs) / 1000));
}
static void wwOpen(const char *why) {
  if (ww.open) { Serial.println("wifi: window already open"); return; }
  if (strlen(wwPass) < 12) { Serial.println("wifi: no password set, window stays shut (use W P <password of 12 to 63 characters>)"); return; }
  char ssid[16]; wwSsid(ssid, sizeof(ssid));
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(ssid, wwPass, 1, 0, 1)) { Serial.println("wifi: hotspot failed to start"); WiFi.mode(WIFI_OFF); return; }
  wwServer.begin();
  ww.open = true; ww.openedMs = ww.lastClientMs = millis(); ww.hadClient = false; ww.stations = 0;
  strlcpy(ww.openedBy, why, sizeof(ww.openedBy));
  Serial.printf("wifi: window OPEN (%s), name %s, page http://%s/\n", why, ssid, WiFi.softAPIP().toString().c_str());
}
// Called once at the end of setup(): decide whether this start opens the window.
static void wwBoot() {
  { char b[40]; strlcpy(wwSlotAtBoot, wwSlotStateName(b, sizeof(b)), sizeof(wwSlotAtBoot)); }
  esp_ota_img_states_t st;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
    wwTrial = true;
    esp_task_wdt_init(WW_TRIAL_WDT_S, true);    // true = restart the chip if the watched task goes silent
    enableLoopWDT();                            // the framework feeds it once per pass of loop()
    Serial.printf("update: this firmware is ON TRIAL for %lu s; a restart before then goes back to the previous firmware\n", (unsigned long)(WW_TRIAL_MS / 1000));
  }
  { const esp_partition_t *bad = esp_ota_get_last_invalid_partition(); if (bad) Serial.printf("update: slot %s holds firmware that FAILED its trial; the pod went back to this one\n", bad->label); }
  esp_reset_reason_t r = esp_reset_reason();
  const char *why = nullptr;
  if (r != ESP_RST_POWERON) why = "not a power-on";
  else if (!wwAuto) why = "power-up opening is turned off (W A 0)";
  else if (wwTrunMin && !wwPrevRan) why = "previous run was too short";
  else if (strlen(wwPass) < 12) why = "no password set";
  if (why) snprintf(wwBootNote, sizeof(wwBootNote), "%s; window stays shut (%s)", wwResetName(r), why);
  else     snprintf(wwBootNote, sizeof(wwBootNote), "%s; previous run long enough; window opened", wwResetName(r));
  if (r == ESP_RST_POWERON) { wwLastPowerOn.magic = WW_RTC_MAGIC; strlcpy(wwLastPowerOn.text, wwBootNote, sizeof(wwLastPowerOn.text)); }
  Serial.printf("wifi: this start: %s\n", wwBootNote);
  if (!why) wwOpen("power-up");
}
// Runs whether the window is open or not: the run-time mark and the USER hold.
static void wwBackground() {
  uint32_t now = millis();
  if (wwTrial && now >= WW_TRIAL_MS) {
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
      wwTrial = false; disableLoopWDT();
      Serial.println("update: trial passed after 60 s; this firmware is now confirmed");
    }
  }
  if (!wwMarked && wwTrunMin && now >= (uint32_t)wwTrunMin * 60000UL) {
    wwMarked = true;
    prefs.begin("meshbox", false); prefs.putUChar("wran", 1); prefs.end();
    Serial.printf("wifi: this run has reached %u min; the next power-on may open the window\n", wwTrunMin);
  }
  // USER must be seen released first, so a line that is stuck or read with the wrong polarity can never open the window.
  static bool armed = false, fired = false; static uint32_t since = 0;
  for (uint8_t i = 0; i < prof->nInputs && i < MAX_INPUTS; i++) {
    if (prof->inputs[i].source != SRC_USER || !inState[i].known) continue;
    if (!inState[i].active) { armed = true; fired = false; since = 0; }
    else if (armed && !fired) {
      if (!since) since = now ? now : 1;
      else if (now - since >= WW_USER_HOLD_MS) { fired = true; Serial.println("wifi: USER held 5 s"); wwOpen("USER"); }
    }
  }
}
static void wwTick() {
  wwBackground();
  if (!ww.open) return;
  wwPixel(true);
  wwServer.handleClient();
  uint32_t now = millis();
  if (ww.restartAt && (int32_t)(now - ww.restartAt) >= 0) { Serial.println("wifi: restarting now"); Serial.flush(); delay(100); ESP.restart(); }
  if (ww.uploading) return;       // never close in the middle of an upload
  uint8_t n = WiFi.softAPgetStationNum();
  if (n != ww.stations) { Serial.printf("wifi: %u client(s) connected\n", n); ww.stations = n; }
  if (n) { ww.hadClient = true; ww.lastClientMs = now; }
  if (now - ww.openedMs >= WW_HARD_MS) wwClose("10 min limit");
  else if (!ww.hadClient && now - ww.openedMs >= WW_NOCLIENT_MS) wwClose("nobody connected");
  else if (ww.hadClient && !n && now - ww.lastClientMs >= WW_AFTERCLIENT_MS) wwClose("client left");
}
static void wwConsole(const char *in) {
  char buf[96]; while (*in == ' ') in++;
  strlcpy(buf, in, sizeof(buf));
  for (int i = (int)strlen(buf) - 1; i >= 0 && (buf[i] == ' ' || buf[i] == '\r' || buf[i] == '\t'); i--) buf[i] = 0;   // trailing spaces
  const char *t = buf;
  if (*t == 0) { wwPrint(); return; }
  if (t[0] == '1' && t[1] == 0) { wwOpen("console"); return; }
  if (t[0] == '0' && t[1] == 0) { if (ww.open) wwClose("console"); else Serial.println("wifi: window is not open"); return; }
  if ((t[0] | 0x20) == 'p' && t[1] == ' ') {
    const char *p = t + 2; while (*p == ' ') p++;
    if (strcasecmp(p, "ERASE") == 0) {
      prefs.begin("meshbox", false); prefs.remove("wpass"); prefs.end();
      wwPass[0] = 0; wwClose("password erased");
      Serial.println("wifi: password erased, the window can no longer open"); return;
    }
    size_t n = strlen(p);
    bool ok = (n >= 12 && n <= 63);
    for (size_t i = 0; ok && i < n; i++) if (p[i] < 33 || p[i] > 126) ok = false;
    if (!ok) { Serial.println("wifi: password must be 12 to 63 characters, no spaces"); return; }
    wwClose("password changed");
    strlcpy(wwPass, p, sizeof(wwPass));
    prefs.begin("meshbox", false); prefs.putString("wpass", wwPass); prefs.end();
    char fp[13]; wwFingerprint(fp);
    Serial.printf("wifi: password set, fingerprint %s\n", fp); return;
  }
  if ((t[0] | 0x20) == 't' && t[1] == ' ') {
    int m = atoi(t + 2);
    if (m < 0 || m > 255) { Serial.println("wifi: minutes must be 0 to 255"); return; }
    wwTrunMin = (uint8_t)m; prefs.begin("meshbox", false); prefs.putUChar("wtrun", wwTrunMin); prefs.end(); wwPrint(); return;
  }
  if ((t[0] | 0x20) == 'a' && t[1] == ' ' && (t[2] == '0' || t[2] == '1') && t[3] == 0) {
    wwAuto = t[2] - '0'; prefs.begin("meshbox", false); prefs.putUChar("wauto", wwAuto); prefs.end(); wwPrint(); return;
  }
  Serial.println("wifi: use  W  |  W 1  |  W 0  |  W P <password>  |  W P ERASE  |  W T <minutes>  |  W A 0|1");
}
#else
static void wwLoad() {}
static void wwBoot() {}
static void wwSetup() {}
static void wwTick() {}
static void wwPrint() { Serial.println("wifi: compiled out (POD_NO_WIFI)"); }
static void wwConsole(const char *t) { (void)t; wwPrint(); }
#endif

// ---------------- console ----------------
static void cfgPrint() {
  Serial.printf("config: hw=%u(%s) strip1=%u px on GPIO%d%s  strip2=%u px on GPIO%d%s  brightness=%u (cap %u, effective %u) group=%u colour=%s%s door=%u(closed contact=%s)\n",
                cfg.hw, prof->name, cfg.pixels[0], prof->ledPin[0], stripOn[0] ? "" : " (off)",
                cfg.pixels[1], prof->ledPin[1], stripOn[1] ? "" : " (off)",
                cfg.brightness, prof->hardCap, effBrightness(), cfg.group, orderIsRgb() ? "RGB" : "GRB", cfg.order ? "" : "(auto)", cfg.door, cfg.door ? "open" : "shut");
}
static String line;
static void handleLine(const String &s) {
  if (s.length() == 0) return;
  int a, b, c, d, e, g;
  const char *t = s.c_str() + 1;
  switch (s[0]) {
    case 'X': case 'x': patternStop(3, "console"); return;
    case '?': hwPrint(); cfgPrint(); lockPrint(); ringsPrint(); wwPrint(); i2cProbe(true); return;
    case 'I': case 'i': i2cProbe(true); return;
    case 'S': case 's': i2cScan(); return;
    case 'R': case 'r': inputsPrint(); return;
    case 'L': case 'l': { int n = sscanf(t, "%d %d %d %d %d", &a, &b, &c, &d, &e);
      if (n >= 4 && a >= 0 && a <= 15 && b >= 0 && b <= 255 && c >= 0 && c <= 255) { ringsCommand((uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d, n == 5 ? (uint16_t)e : 0); return; } break; }
    case 'K': case 'k': lockConsole(t); return;
    case 'W': case 'w': wwConsole(t); return;
    case 'E': case 'e': { int n = sscanf(t, "%d %d", &a, &b); if (n >= 1) { emitEvent((uint8_t)a, n == 2 ? (uint8_t)b : 0); return; } break; }
    case 'C': case 'c': { int n = sscanf(t, "%d %d %d %d %d", &a, &b, &c, &d, &e);
      if (n >= 4) { uint8_t sel = (n == 5) ? (e & 3) : 0; uint8_t f[8] = {1, 1, (uint8_t)(sel << 6), (uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)(d & 0xFF), (uint8_t)(d >> 8)}; handleFrame(f, 8, "console"); return; } break; }
    case 'P': case 'p': { int n = sscanf(t, "%d %d %d %d %d %d", &a, &b, &c, &d, &e, &g);
      if (n >= 5) { uint8_t sel = (n == 6) ? (g & 3) : 0; uint8_t f[8] = {1, 1, (uint8_t)((sel << 6) | (a & 0x3F)), (uint8_t)b, (uint8_t)c, (uint8_t)d, (uint8_t)(e & 0xFF), (uint8_t)(e >> 8)}; handleFrame(f, 8, "console"); return; } break; }
    case 'N': case 'n': if (sscanf(t, "%d", &a) == 1 && a > 0 && a <= LED_COUNT_MAX) { patternStop(3, "reconfig"); stripsFlush(); cfg.pixels[0] = a; cfgSave(); stripsSetup(); cfgPrint(); return; } break;
    case 'M': case 'm': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= LED_COUNT_MAX) { patternStop(3, "reconfig"); stripsFlush(); cfg.pixels[1] = a; cfgSave(); stripsSetup(); cfgPrint(); return; } break;
    case 'B': case 'b': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= 255) { cfg.brightness = a; cfgSave(); for (int k = 0; k < 2; k++) if (stripOn[k]) { strips[k].setBrightness(effBrightness()); dirty[k] = true; } cfgPrint(); return; } break;
    case 'G': case 'g': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= 255) { cfg.group = a; cfgSave(); cfgPrint(); return; } break;
    case 'O': case 'o': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= 2) { cfg.order = a; cfgSave(); patternStop(3, "reconfig"); stripsFlush(); stripsSetup(); cfgPrint(); return; } break;
    case 'D': case 'd': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= 1) { cfg.door = a; cfgSave(); doorRebaseline(); cfgPrint(); return; } break;
    case 'H': case 'h': if (sscanf(t, "%d", &a) == 1 && a >= 0 && a <= 2) { cfg.hw = a; cfgSave(); Serial.println("hardware setting saved; rebooting to apply"); delay(200); ESP.restart(); } break;
  }
  Serial.println("? P pat r g b secs [strip] | C r g b secs [strip] | X | E src [state] | N px1 | M px2 | B bright | G group | H hw | O order (0 auto,1 GRB,2 RGB) | D door (0 closed=shut,1 closed=open) | K (lock) | W (wifi window) | I | S (i2c scan) | R (raw inputs) | L mask bright fade mode [secs] (rings) | ?");
}

// ---------------- setup / loop ----------------
void setup() {
  // GPIO3 is the screen backlight on v2 and has no pull-down on rev C: hold it LOW before anything else.
  // On v1 the same pin is LED data, where idle-LOW is also correct.
  pinMode(GPIO3_PIN, OUTPUT); digitalWrite(GPIO3_PIN, LOW);
  // v2 LED data lines feed 5 V buffers: hold them LOW until the LED library takes the pins over.
  // On v1 both pins only reach J1 (pin 11 and pin 8), so this is harmless there.
  pinMode(V2_LED1_PIN, OUTPUT); digitalWrite(V2_LED1_PIN, LOW);
  pinMode(V2_LED2_PIN, OUTPUT); digitalWrite(V2_LED2_PIN, LOW);

  Serial.begin(115200);
  cfgLoad();
  lockLoad();
  wwLoad();
  periphLink.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(50);
  delay(BOOT_CONSOLE_WAIT_MS);      // give the USB console time to reconnect after a reset ("?" repeats the report anyway)
  i2cProbe(true);
  hwSelect();
  stripsSetup();
  bleSetup();
  wwSetup();

  randomSeed(esp_random());
  Serial.printf("meshbox-periph %s ready (link rx=%d tx=%d)\n", FW_VERSION, LINK_RX_PIN, LINK_TX_PIN);
  cfgPrint();
  lockPrint();
  wwBoot();
}

void loop() {
  pollLink();
  pollInputs();
  if (blePending) { uint8_t f[8]; uint8_t n = bleLen; memcpy(f, bleFrame, n); blePending = false; handleFrame(f, n, "ble"); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleLine(line); line = ""; }
    else if (c == 8 || c == 127) { if (line.length()) line.remove(line.length() - 1); }   // backspace
    else if (c >= 32 && line.length() < 128) line += c;                                   // other control characters are dropped
  }
#ifdef POD_TEST_BAD
  if (millis() > 10000) {
#if POD_TEST_BAD == 1
    Serial.println("TEST BUILD: crashing now"); Serial.flush(); delay(50); abort();
#else
    Serial.println("TEST BUILD: freezing now"); Serial.flush(); while (true) { }
#endif
  }
#endif
  patternTick(0); patternTick(1);
  ringsTick();
  wwTick();
  stripsFlush();
}
