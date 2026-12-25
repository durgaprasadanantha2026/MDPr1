/* ============================================================================
   qflow_arduino_r4.ino
   Q-FLOW  ::  ROLE 1  ::  QUANTUM-INSPIRED OPTIMIZATION ENGINE
   Target : Official Arduino UNO R4 WiFi (Renesas RA4M1, Cortex-M4 @ 48 MHz,
            ESP32-S3 wireless co-processor) running STANDALONE - no Raspberry
            Pi, no Jetson, no second MCU in the loop.

   WHAT THIS SKETCH DOES, ONCE PER OPTIMIZATION CYCLE
     1. Samples the two local HC-SR04 stop-line sensors (moving average with
        spurious-echo rejection) and ingests optional remote South/West lane
        distances plus LD1115H Doppler speeds from the UDP :5005 JSON stream.
     2. Converts distances to queue counts Q_i and builds the BPR-style
        dynamic approach weight  w_i = L/(v+eps) * (1 + gamma*(Q_i/Qmax)^2).
     3. Formulates the 4-variable QUBO  H(x) = sum c_i x_i + sum Q_ij x_i x_j
        with conflict penalty P1 = 1000 and switching penalty P2 = 15.
     4. Solves it twice: exact enumeration of all 2^4 = 16 states, and a
        Quantum-Behaved Particle Swarm Optimizer (delta potential well,
        12 particles, 25 iterations, beta = 0.75).  Both are timed with
        micros() and both results are printed.
     5. Enforces the physical one-hot phase constraint, inserts an all-red
        clearance step when the phase changes, drives the four 5 V relay
        channels on D2..D5, and mirrors the active phase on the onboard
        12x8 LED matrix.
     6. Prints a full diagnostic block at 115200 baud.

   Everything is scheduled with millis() in loop(): no delay() freezes the
   telemetry, the UDP socket or the serial console.  The only bounded waits are
   the 10 us HC-SR04 trigger pulse, pulseIn() (hard-capped at 25 ms) and the
   one-time 1.5 s serial-port settle in setup().

   ---------------------------------------------------------------------------
   WIRING
   ---------------------------------------------------------------------------
     D2  RELAY_NS_GREEN_PIN  -> relay module 1, channel 1  (x0, NS through)
     D3  RELAY_EW_GREEN_PIN  -> relay module 2, channel 1  (x1, EW through)
     D4  RELAY_NS_LEFT_PIN   -> relay module 1, channel 2  (x2, NS left turn)
     D5  RELAY_CLEAR_PIN     -> relay module 2, channel 2  (x3, all-red)
     D6  TRIG_N_PIN          -> HC-SR04 North TRIG
     D7  ECHO_N_PIN          <- HC-SR04 North ECHO  (5 V signal, direct: the RA4M1 runs 5 V logic)
     D8  TRIG_E_PIN          -> HC-SR04 East  TRIG
     D9  ECHO_E_PIN          <- HC-SR04 East  ECHO
     Common 5 V and GND from the board to both relay modules and both sensors.
     The relay boards must be the opto-isolated/transistor "module" type: a GPIO
     is rated 8 mA, so it drives the module's IN pin only, while the coils draw
     their current from the 5 V rail.  Never hang a bare relay coil on a pin.
     Relay modules are active-LOW by default: flip RELAY_ACTIVE_LOW to 0 for
     active-HIGH boards.  All four channels are de-energised at boot.

   ---------------------------------------------------------------------------
   UDP :5005 TELEMETRY CONTRACT  (all keys optional, any ordering)
   ---------------------------------------------------------------------------
     {"north_cm":183.0,"south_cm":199.2,"east_cm":66.2,"west_cm":300.0,
      "v_north":8.0,"v_south":6.4,"v_east":9.1,"v_west":8.0}

     *_cm   stop-line distance in cm, converted with the same rule as the
            Python engine:  Q = max(0, floor((300 - d) / 45)), clamped to 10.
            Local ultrasonic readings always win for North and East; a remote
            value is used only when the local echo is missing.
     v_*    approach speed in m/s from the LD1115H radar.  Absent -> the
            nominal 8.33 m/s (30 km/h) is assumed.
     queue_depth_cm   legacy single-value packet emitted by MDPr1.py's firmware
            mirror; applied to the South approach so both firmwares interoperate.
     Packets older than REMOTE_STALE_MS are ignored, so the controller falls
     back to local sensors automatically.  A datagram above 255 bytes is
     truncated.

   ---------------------------------------------------------------------------
   FILESYSTEM NOTE
   ---------------------------------------------------------------------------
   This is the only .ino in the sketch folder.  Copy the folder to
   "qflow_arduino_r4" (folder name == sketch name) for the Arduino IDE, select
   board "Arduino UNO R4 WiFi", fill in WIFI_SSID/WIFI_PASS below, and upload.
   ========================================================================== */

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <WiFiS3.h>
#include <WiFiUdp.h>
#include "Arduino_LED_Matrix.h"
/* Watchdog: prefer the Renesas RA4M1 hardware WDT (WDT.h) which can reset
   the MCU even on a hard hang; fall back to a software reset via the Cortex-M4
   SCB->AIRCR register if the core does not expose WDT.h.  The hardware path
   uses WDT.refresh() (the method name in the renesas_uno core).  If your core
   uses WDT.reset() instead, change the call below. */
#if __has_include(<WDT.h>)
#include <WDT.h>
#define QFLOW_HAS_HW_WDT 1
#else
#define QFLOW_HAS_HW_WDT 0
#endif

/* ==========================================================================
   SECTION 1 :: PIN MAP
   ========================================================================== */

static const uint8_t RELAY_NS_GREEN_PIN = 2;  /* D2 */
static const uint8_t RELAY_EW_GREEN_PIN = 3;  /* D3 */
static const uint8_t RELAY_NS_LEFT_PIN = 4;   /* D4 */
static const uint8_t RELAY_CLEAR_PIN = 5;     /* D5 */

static const uint8_t TRIG_N_PIN = 6;
static const uint8_t ECHO_N_PIN = 7;
static const uint8_t TRIG_E_PIN = 8;
static const uint8_t ECHO_E_PIN = 9;

static const uint8_t RELAY_PINS[4] = {RELAY_NS_GREEN_PIN, RELAY_EW_GREEN_PIN,
                                      RELAY_NS_LEFT_PIN, RELAY_CLEAR_PIN};

/* 1 = the relay coil is energised by a LOW level (the common 5 V blue module),
   0 = energised by a HIGH level.  One line to change for either module type. */
#define RELAY_ACTIVE_LOW 1

/* ==========================================================================
   SECTION 2 :: Wi-Fi / UDP CONFIGURATION
   ========================================================================== */

static const char WIFI_SSID[] = ""; /* <- your network name, "" = offline mode */
static const char WIFI_PASS[] = ""; /* <- your network password              */

static const uint16_t UDP_INGRESS_PORT = 5005;
static const uint16_t UDP_PACKET_MAX = 256;

/* ==========================================================================
   SECTION 3 :: TRAFFIC / QUBO TUNING
   ========================================================================== */

static const float SEGMENT_LENGTH_M = 120.0f;    /* L_i   approach length     */
static const float LANE_CAPACITY_QMAX = 10.0f;   /* Q_max vehicles per lane   */
static const float CONGESTION_GAMMA = 0.15f;     /* gamma BPR multiplier      */
static const float SPEED_EPSILON = 0.1f;         /* epsilon keeps w finite    */
static const float SENSOR_MAX_CM = 300.0f;       /* detection zone            */
static const float SENSOR_MIN_CM = 2.0f;         /* HC-SR04 blind zone        */
static const float CM_PER_VEHICLE = 45.0f;       /* bumper-to-bumper spacing  */
static const float NOMINAL_SPEED_MPS = 8.33f;    /* 30 km/h, no radar present */
static const float SPURIOUS_ECHO_CM = 120.0f;    /* single-sample jump limit  */
static const uint8_t SPURIOUS_ECHO_RUN = 3;      /* rejections before re-lock */

static const float P1_CONFLICT_PENALTY = 1000.0f;
static const float P2_SWITCH_PENALTY = 15.0f;

static const uint8_t QPSO_PARTICLES = 12;
static const uint8_t QPSO_ITERATIONS = 25;
static const float QPSO_BETA = 0.75f;

/* ==========================================================================
   SECTION 4 :: SCHEDULING / TIMEOUTS
   ========================================================================== */

static const uint32_t SENSOR_INTERVAL_MS = 200; /* HC-SR04 needs >= 60 ms per ping */
static const uint32_t OPTIMISE_INTERVAL_MS = 1000;
static const uint32_t CLEARANCE_MS = 2000; /* 2.0 s all-red (spec 6.3: 1.5-2.0 s) */
static const uint32_t ECHO_TIMEOUT_US = 25000; /* 25000 us <-> ~4.3 m (spec 6.6) */
static const uint32_t MIN_GREEN_MS = 5000;  /* min green hold, anti chatter (spec 6.5) */
static const uint32_t MAX_RED_MS = 45000;   /* max red starvation cap (spec 6.5) */
static const uint32_t SENSOR_STAGGER_MS = 15; /* North/East trigger stagger (spec 6.6) */
#define ENABLE_UART_RADAR 0  /* set to 1 to parse LD1115H speed on Serial1 (D0/D1) */
#define WATCHDOG_TIMEOUT_MS 4000  /* software watchdog: reset if loop stalls this long */
static const uint32_t REMOTE_STALE_MS = 3000;
static const uint32_t WIFI_CONNECT_TIMEOUT_MS = 8000;
static const uint32_t WIFI_RETRY_MS = 10000;
static const uint8_t ECHO_FILTER_LEN = 3;

/* ==========================================================================
   SECTION 5 :: PHASE MODEL
   ========================================================================== */

enum Lane : uint8_t { LANE_N = 0, LANE_S = 1, LANE_E = 2, LANE_W = 3, LANE_COUNT = 4 };
enum Phase : uint8_t { PHASE_NS_GREEN = 0, PHASE_EW_GREEN = 1, PHASE_NS_LEFT = 2, PHASE_CLEAR = 3 };

static const char *const LANE_TAG[LANE_COUNT] = {"N", "S", "E", "W"};
static const char *const PHASE_NAME[4] = {"NS_GREEN_EW_RED", "EW_GREEN_NS_RED",
                                          "NS_LEFT_TURN", "ALL_RED_CLEAR"};

/* Relay bitmask table: bit k drives RELAY_PINS[k] = D2..D5. */
static const uint8_t RELAY_TABLE[4][4] = {
    {1, 0, 0, 1}, /* phase 0 : NS green, EW red            */
    {0, 1, 1, 0}, /* phase 1 : NS red,   EW green          */
    {1, 1, 0, 1}, /* phase 2 : NS protected left           */
    {0, 0, 0, 0}, /* phase 3 : all-red clearance, no green */
};

/* Approach served by each phase (LANE_N, LANE_S, LANE_E, LANE_W; -1 = none). */
static const int8_t PHASE_LANES[4][2] = {{LANE_N, LANE_S},
                                         {LANE_E, LANE_W},
                                         {LANE_N, LANE_S},
                                         {-1, -1}};

/* Fraction of an approach's demand each phase actually releases. */
static const float PHASE_DEMAND_FACTOR[4] = {1.00f, 1.00f, 0.55f, 0.00f};

/* ==========================================================================
   SECTION 6 :: LED MATRIX FRAMES (12 columns x 8 rows)
   ========================================================================== */

static const uint8_t LED_ROWS = 8;
static const uint8_t LED_COLS = 12;

/* const: keeps the 384-byte frame table in flash instead of SRAM.  Cast to
   uint8_t* at the renderBitmap() call site for API compatibility. */
static const uint8_t LED_FRAMES[4][8][12] = {
    /* phase 0 :: NS - vertical double arrow */
    {
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0},
    },
    /* phase 1 :: EW - horizontal double arrow */
    {
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
        {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    },
    /* phase 2 :: LT - left-turn arrow */
    {
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        {0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0},
        {0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0},
        {0, 0, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0},
        {0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0},
        {0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0},
    },
    /* phase 3 :: CLR - hollow frame (all-red clearance) */
    {
        {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1},
        {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    },
};

/* ==========================================================================
   SECTION 7 :: GLOBAL STATE
   ========================================================================== */

WiFiUDP udp;
ArduinoLEDMatrix matrix;

/* -- live telemetry, one slot per approach --------------------------------- */
static float laneDistanceCm[LANE_COUNT];
static uint8_t laneQueue[LANE_COUNT];
static float laneSpeedMps[LANE_COUNT];
static float laneWeight[LANE_COUNT];

/* -- HC-SR04 moving-average filters ---------------------------------------- */
struct EchoFilter {
  float samples[ECHO_FILTER_LEN];
  uint8_t count;
  uint8_t writeIndex;
  float average;
  uint8_t rejectRun;
};

static EchoFilter echoFilter[LANE_COUNT];

/* -- remote UDP telemetry --------------------------------------------------- */
static float remoteDistanceCm[LANE_COUNT];
static float remoteSpeedMps[LANE_COUNT];
static bool remoteHaveDistance[LANE_COUNT];
static bool remoteHaveSpeed[LANE_COUNT];
static uint32_t lastRemoteMs = 0;
static uint32_t remotePacketCount = 0;

/* -- QUBO model: c[4] linear, Q[4][4] symmetric conflict penalties --------- */
static float c[4];
static float Q[4][4];

/* -- solver outputs --------------------------------------------------------- */
static int lastExactVector[4];
static int lastQpsoVector[4];
static float lastExactEnergy = 0.0f;
static float lastQpsoEnergy = 0.0f;
static uint32_t lastExactUs = 0;
static uint32_t lastQpsoUs = 0;
static bool lastSolverUsedQpso = false;

/* -- actuation / scheduling state ------------------------------------------ */
static uint8_t currentPhase = PHASE_CLEAR; /* boot state: all channels off */
static uint8_t pendingPhase = PHASE_CLEAR;
static bool clearanceActive = false;
static uint32_t clearanceEndsMs = 0;
static uint8_t currentBitmask[4] = {0, 0, 0, 0};

/* Min-green / max-red tracking (spec 6.5). */
static uint32_t phaseStartMs = 0;
static uint32_t lastActiveMs[4] = {0, 0, 0, 0};

/* Software watchdog state. */
static uint32_t lastLoopMs = 0;

static uint32_t lastSensorMs = 0;
static uint32_t lastOptimiseMs = 0;
static uint32_t cycleCount = 0;

/* Staggered East trigger (spec 6.6): North pings immediately, East 15 ms later. */
static bool eastPending = false;
static uint32_t eastPendingMs = 0;

#if ENABLE_UART_RADAR
/* LD1115H 24 GHz Doppler radar on Serial1 (D0/D1). */
static char radarBuffer[64];
static uint8_t radarIndex = 0;
#endif

/* -- Wi-Fi state machine ---------------------------------------------------- */
enum WifiState : uint8_t { WIFI_OFFLINE, WIFI_DOWN, WIFI_CONNECTING, WIFI_ONLINE };
static WifiState wifiState = WIFI_DOWN;
static bool wifiEnabled = true;
static bool udpListening = false;
static uint32_t wifiAttemptMs = 0;
static uint32_t wifiNextAttemptMs = 0;

/* -- deterministic-ish PRNG for QPSO (no reliance on random()/seed state) -- */
static uint32_t rngState = 0x9E3779B9u;

static float rngFloat01(void) {
  rngState ^= rngState << 13;
  rngState ^= rngState >> 17;
  rngState ^= rngState << 5;
  /* 24 bits -> [0,1), never exactly 1.0 */
  return (float)(rngState >> 8) * (1.0f / 16777216.0f);
}

/* ==========================================================================
   SECTION 8 :: RELAY ACTUATION
   ========================================================================== */

static uint8_t relayLevel(uint8_t onBit) {
#if RELAY_ACTIVE_LOW
  return onBit ? LOW : HIGH;
#else
  return onBit ? HIGH : LOW;
#endif
}

static void applyPhaseBits(uint8_t phase) {
  const uint8_t *bits = RELAY_TABLE[phase & 0x03];
  for (uint8_t k = 0; k < 4; k++) {
    currentBitmask[k] = bits[k];
    digitalWrite(RELAY_PINS[k], relayLevel(bits[k]));
  }
}

static void ledRender(uint8_t phase) {
  matrix.renderBitmap((uint8_t *)LED_FRAMES[phase & 0x03], LED_ROWS, LED_COLS);
}

static void allRelaysOff(void) {
  for (uint8_t k = 0; k < 4; k++) {
    currentBitmask[k] = 0;
    digitalWrite(RELAY_PINS[k], relayLevel(0));
  }
}

/* ==========================================================================
   SECTION 9 :: SENSOR ACQUISITION
   ========================================================================== */

/* One HC-SR04 ping.  Returns cm, or a negative value when no echo arrived. */
static float readUltrasonicCm(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long echoUs = pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);
  if (echoUs == 0) return -1.0f;
  /* 343 m/s at 20 C == 0.0343 cm/us round trip -> 0.01715 cm/us one way */
  return (float)echoUs * 0.01715f;
}

/* Moving average of ECHO_FILTER_LEN samples plus single-sample spike rejection.
   A run of SPURIOUS_ECHO_RUN rejected readings re-locks the filter, so a real,
   permanent change in queue length is never locked out. */
static bool echoFilterPush(EchoFilter &f, float rawCm, float &filteredCm) {
  if (rawCm < SENSOR_MIN_CM || rawCm > SENSOR_MAX_CM) return false;

  if (f.count > 0) {
    float deviation = fabsf(rawCm - f.average);
    if (deviation > SPURIOUS_ECHO_CM) {
      f.rejectRun++;
      if (f.rejectRun < SPURIOUS_ECHO_RUN) return false;
      /* persistent change: drop history and accept the new level */
      f.count = 0;
      f.writeIndex = 0;
      f.average = rawCm;
      f.rejectRun = 0;
      f.samples[0] = rawCm;
      f.count = 1;
      f.writeIndex = 1;
      filteredCm = rawCm;
      return true;
    }
  }
  f.rejectRun = 0;

  f.samples[f.writeIndex] = rawCm;
  f.writeIndex = (uint8_t)((f.writeIndex + 1) % ECHO_FILTER_LEN);
  if (f.count < ECHO_FILTER_LEN) f.count++;

  float sum = 0.0f;
  for (uint8_t k = 0; k < f.count; k++) sum += f.samples[k];
  f.average = sum / (float)f.count;
  filteredCm = f.average;
  return true;
}

static uint8_t distanceToQueue(float distanceCm) {
  float clamped = distanceCm;
  if (clamped < 0.0f) clamped = 0.0f;
  if (clamped > SENSOR_MAX_CM) clamped = SENSOR_MAX_CM;

  float vehicles = floorf((SENSOR_MAX_CM - clamped) / CM_PER_VEHICLE);
  if (vehicles < 0.0f) vehicles = 0.0f;
  if (vehicles > LANE_CAPACITY_QMAX) vehicles = LANE_CAPACITY_QMAX;
  return (uint8_t)vehicles;
}

static bool remoteFresh(uint32_t now) {
  return lastRemoteMs != 0 && (now - lastRemoteMs) < REMOTE_STALE_MS;
}

/* Fuse one lane: local echo first, fresh remote distance as fallback, keep the
   previous value when neither is available - never inject a phantom queue. */
static void updateLane(uint8_t lane, float rawCm, bool haveRemoteDistance,
                       uint32_t now) {
  /* An echo beyond the 300 cm zone is not a fault, it is an empty approach:
     clamp it to the zone edge so the filter can re-lock and the queue falls to
     zero, instead of the last reading freezing forever behind the range check. */
  if (rawCm > SENSOR_MAX_CM) rawCm = SENSOR_MAX_CM;

  float filtered = 0.0f;
  bool haveLocal = echoFilterPush(echoFilter[lane], rawCm, filtered);

  if (haveLocal) {
    laneDistanceCm[lane] = filtered;
  } else if (haveRemoteDistance && remoteHaveDistance[lane] && remoteFresh(now)) {
    float remoteCm = remoteDistanceCm[lane];
    if (remoteCm < SENSOR_MIN_CM) remoteCm = SENSOR_MIN_CM;
    if (remoteCm > SENSOR_MAX_CM) remoteCm = SENSOR_MAX_CM;
    laneDistanceCm[lane] = remoteCm;
  }

  if (remoteHaveSpeed[lane] && remoteFresh(now) && remoteSpeedMps[lane] > 0.0f) {
    laneSpeedMps[lane] = remoteSpeedMps[lane];
  } else {
    laneSpeedMps[lane] = NOMINAL_SPEED_MPS;
  }

  laneQueue[lane] = distanceToQueue(laneDistanceCm[lane]);

  float ratio = (float)laneQueue[lane] / LANE_CAPACITY_QMAX;
  laneWeight[lane] = (SEGMENT_LENGTH_M / (laneSpeedMps[lane] + SPEED_EPSILON)) *
                     (1.0f + CONGESTION_GAMMA * ratio * ratio);
}

static void sampleSensors(uint32_t now) {
  float northCm = readUltrasonicCm(TRIG_N_PIN, ECHO_N_PIN);
  updateLane(LANE_N, northCm, true, now);

  /* Stagger the East trigger by SENSOR_STAGGER_MS to avoid acoustic cross-talk. */
  eastPending = true;
  eastPendingMs = now + SENSOR_STAGGER_MS;

  /* South / West have no local sensor: remote telemetry or previous value. */
  updateLane(LANE_S, -1.0f, true, now);
  updateLane(LANE_W, -1.0f, true, now);
}

static void servicePendingEast(uint32_t now) {
  if (!eastPending) return;
  if ((int32_t)(now - eastPendingMs) < 0) return;
  eastPending = false;
  float eastCm = readUltrasonicCm(TRIG_E_PIN, ECHO_E_PIN);
  updateLane(LANE_E, eastCm, true, now);
}

#if ENABLE_UART_RADAR
static void serviceRadarUart(uint32_t now) {
  while (Serial1.available() > 0) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (radarIndex > 0) {
        radarBuffer[radarIndex] = '\0';
        char *endPtr = NULL;
        float speed = strtof(radarBuffer, &endPtr);
        if (endPtr != radarBuffer && speed >= 0.0f && speed <= 60.0f) {
          /* Apply the measured speed to all approaches (single radar). */
          for (uint8_t lane = 0; lane < LANE_COUNT; lane++) {
            remoteSpeedMps[lane] = speed;
            remoteHaveSpeed[lane] = true;
          }
          lastRemoteMs = now;
        }
        radarIndex = 0;
      }
    } else if (radarIndex < sizeof(radarBuffer) - 1) {
      radarBuffer[radarIndex++] = c;
    }
  }
}
#endif

/* ==========================================================================
   SECTION 10 :: UDP INGRESS
   ========================================================================== */

/* Find "key": <number> in a flat JSON object and parse it as a float. */
static bool jsonNumber(const char *json, const char *key, float &outValue) {
  char pattern[24];
  int written = snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  if (written <= 0 || written >= (int)sizeof(pattern)) return false;

  const char *found = strstr(json, pattern);
  if (found == NULL) return false;

  const char *cursor = found + strlen(pattern);
  while (*cursor == ' ' || *cursor == '\t') cursor++;
  if (*cursor != ':') return false;
  cursor++;
  while (*cursor == ' ' || *cursor == '\t') cursor++;

  char *endPtr = NULL;
  float value = strtof(cursor, &endPtr);
  if (endPtr == cursor) return false;
  if (value != value) return false; /* NaN guard */

  outValue = value;
  return true;
}

static void applyDatagram(const char *json, uint32_t now, int packetSize) {
  bool used = false;
  float value = 0.0f;

  static const char *const DISTANCE_KEYS[LANE_COUNT] = {"north_cm", "south_cm",
                                                        "east_cm", "west_cm"};
  static const char *const SPEED_KEYS[LANE_COUNT] = {"v_north", "v_south",
                                                     "v_east", "v_west"};

  for (uint8_t lane = 0; lane < LANE_COUNT; lane++) {
    if (jsonNumber(json, DISTANCE_KEYS[lane], value)) {
      remoteDistanceCm[lane] = value;
      remoteHaveDistance[lane] = true;
      used = true;
    }
    if (jsonNumber(json, SPEED_KEYS[lane], value)) {
      remoteSpeedMps[lane] = value;
      remoteHaveSpeed[lane] = true;
      used = true;
    }
  }

  if (!used && jsonNumber(json, "queue_depth_cm", value)) {
    /* Legacy scalar from MDPr1.py's firmware mirror: apply to South. */
    remoteDistanceCm[LANE_S] = value;
    remoteHaveDistance[LANE_S] = true;
    used = true;
  }

  if (used) {
    lastRemoteMs = now;
    remotePacketCount++;
  } else {
    Serial.print("[NET ] datagram ignored, ");
    Serial.print(packetSize);
    Serial.println(" B, no known keys");
  }
}

static void serviceUdp(uint32_t now) {
  if (!udpListening) return;

  /* Drain at most four datagrams per pass so the control loop stays on time. */
  for (uint8_t drain = 0; drain < 4; drain++) {
    int packetSize = udp.parsePacket();
    if (packetSize <= 0) return;

    char buffer[UDP_PACKET_MAX];
    int length = udp.read(buffer, UDP_PACKET_MAX - 1);
    if (length <= 0) continue;
    buffer[length] = '\0';
    applyDatagram(buffer, now, packetSize);
  }
}

/* ==========================================================================
   SECTION 11 :: Wi-Fi STATE MACHINE (never blocks)
   ========================================================================== */

static void printIpAddress(IPAddress ip) {
  Serial.print(ip[0]);
  Serial.print('.');
  Serial.print(ip[1]);
  Serial.print('.');
  Serial.print(ip[2]);
  Serial.print('.');
  Serial.print(ip[3]);
}

static void serviceWifi(uint32_t now) {
  if (!wifiEnabled) return;

  if (wifiState == WIFI_ONLINE) {
    if (WiFi.status() == WL_CONNECTED) return;
    wifiState = WIFI_DOWN;
    udpListening = false;
    udp.stop();
    wifiNextAttemptMs = now;
    Serial.println("[NET ] Wi-Fi link lost, continuing on local sensors");
  }

  if (wifiState == WIFI_DOWN && (int32_t)(now - wifiNextAttemptMs) >= 0) {
    Serial.print("[NET ] Wi-Fi connecting to \"");
    Serial.print(WIFI_SSID);
    Serial.println("\"");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    wifiState = WIFI_CONNECTING;
    wifiAttemptMs = now;
    return;
  }

  if (wifiState == WIFI_CONNECTING) {
    if (WiFi.status() == WL_CONNECTED) {
      wifiState = WIFI_ONLINE;
      Serial.print("[NET ] Wi-Fi up, ip=");
      printIpAddress(WiFi.localIP());
      Serial.println();
      udp.begin(UDP_INGRESS_PORT);
      udpListening = true;
      lastRemoteMs = now;
      Serial.print("[NET ] UDP ingress listening on port ");
      Serial.println(UDP_INGRESS_PORT);
    } else if ((now - wifiAttemptMs) >= WIFI_CONNECT_TIMEOUT_MS) {
      wifiState = WIFI_DOWN;
      wifiNextAttemptMs = now + WIFI_RETRY_MS;
      Serial.print("[NET ] Wi-Fi connect timeout, retry in ");
      Serial.print(WIFI_RETRY_MS / 1000);
      Serial.println(" s");
    }
  }
}

/* ==========================================================================
   SECTION 12 :: QUBO FORMULATION
   ========================================================================== */

static float quboEnergy(const int x[4]) {
  float h = 0.0f;
  for (uint8_t i = 0; i < 4; i++) {
    h += c[i] * (float)x[i];
  }
  for (uint8_t i = 0; i < 4; i++) {
    for (uint8_t j = (uint8_t)(i + 1); j < 4; j++) {
      if (x[i] && x[j]) h += Q[i][j];
    }
  }
  return h;
}

static void buildQubo(uint8_t previousPhase) {
  for (uint8_t phase = 0; phase < 4; phase++) {
    float served = 0.0f;
    for (uint8_t slot = 0; slot < 2; slot++) {
      int8_t lane = PHASE_LANES[phase][slot];
      if (lane < 0) continue;
      served += laneWeight[lane] * (float)laneQueue[lane];
    }

    float prevBit = (phase == previousPhase) ? 1.0f : 0.0f;
    /* c_i = -demand served by phase i + P2 * (1 - 2 * prev_i) */
    c[phase] = -(served * PHASE_DEMAND_FACTOR[phase]) +
               P2_SWITCH_PENALTY * (1.0f - 2.0f * prevBit);
  }

  for (uint8_t i = 0; i < 4; i++) {
    for (uint8_t j = 0; j < 4; j++) {
      Q[i][j] = 0.0f;
    }
  }
  /* All four indicators are alternative allocations of the same intersection,
     so every unordered pair is mutually exclusive and carries P1.  The three
     pairs named by the specification (0,1), (0,3) and (2,3) are included. */
  for (uint8_t i = 0; i < 4; i++) {
    for (uint8_t j = (uint8_t)(i + 1); j < 4; j++) {
      Q[i][j] = P1_CONFLICT_PENALTY;
      Q[j][i] = P1_CONFLICT_PENALTY;
    }
  }
}

/* ==========================================================================
   SECTION 13 :: SOLVERS
   ========================================================================== */

/* Tie-break score: prefer a one-hot state, then the currently active phase,
   then the lowest phase index.  Keeps a stale queue from flipping the light. */
static int tieScore(const int x[4], uint8_t previousPhase) {
  int ones = x[0] + x[1] + x[2] + x[3];
  if (ones != 1) return (ones == 0) ? -1000 : -500;

  int phase = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (x[i]) phase = (int)i;
  }
  if (phase == (int)previousPhase) return 100;
  return 10 - phase;
}

/* Exact combinatorial evaluator: all 2^4 = 16 binary states. */
static void solveQUBOExact(int best[4], float &bestEnergy, uint32_t &elapsedUs,
                           uint8_t previousPhase) {
  uint32_t startUs = micros();

  float bestH = 1.0e9f;
  int bestVector[4] = {0, 0, 0, 0};
  int bestScore = -2000;

  for (uint8_t mask = 0; mask < 16; mask++) {
    int candidate[4] = {(mask >> 3) & 1, (mask >> 2) & 1, (mask >> 1) & 1, mask & 1};
    float h = quboEnergy(candidate);
    int score = tieScore(candidate, previousPhase);

    bool better = (h < bestH - 1.0e-4f);
    bool tied = (fabsf(h - bestH) <= 1.0e-4f) && (score > bestScore);

    if (better || tied) {
      bestH = h;
      bestScore = score;
      for (uint8_t i = 0; i < 4; i++) bestVector[i] = candidate[i];
    }
  }

  for (uint8_t i = 0; i < 4; i++) best[i] = bestVector[i];
  bestEnergy = bestH;
  elapsedUs = micros() - startUs;
}

/* Quantum-Behaved Particle Swarm Optimizer, delta potential well:
     x(t+1) = p +- beta * |mbest - x(t)| * ln(1/u)
   The returned vector is the best binary state any particle has visited, so
   the reported energy always belongs to the reported vector. */
static void solveQPSO(int best[4], float &bestEnergy, uint32_t &elapsedUs) {
  float position[QPSO_PARTICLES][4];
  float personalBest[QPSO_PARTICLES][4];
  float personalBestEnergy[QPSO_PARTICLES];
  float globalBestPosition[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  int globalBestVector[4] = {0, 0, 0, 0};
  float globalBestEnergy = 1.0e9f;

  uint32_t startUs = micros();

  for (uint8_t particle = 0; particle < QPSO_PARTICLES; particle++) {
    int binary[4];
    for (uint8_t dim = 0; dim < 4; dim++) {
      position[particle][dim] = rngFloat01();
      personalBest[particle][dim] = position[particle][dim];
      binary[dim] = (position[particle][dim] > 0.5f) ? 1 : 0;
    }
    personalBestEnergy[particle] = quboEnergy(binary);
    if (personalBestEnergy[particle] < globalBestEnergy) {
      globalBestEnergy = personalBestEnergy[particle];
      for (uint8_t dim = 0; dim < 4; dim++) {
        globalBestPosition[dim] = position[particle][dim];
        globalBestVector[dim] = binary[dim];
      }
    }
  }

  for (uint8_t iteration = 0; iteration < QPSO_ITERATIONS; iteration++) {
    float meanBest[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (uint8_t dim = 0; dim < 4; dim++) {
      for (uint8_t particle = 0; particle < QPSO_PARTICLES; particle++) {
        meanBest[dim] += personalBest[particle][dim];
      }
      meanBest[dim] /= (float)QPSO_PARTICLES;
    }

    for (uint8_t particle = 0; particle < QPSO_PARTICLES; particle++) {
      int binary[4];
      for (uint8_t dim = 0; dim < 4; dim++) {
        float phi = rngFloat01();
        float attractor =
            phi * personalBest[particle][dim] + (1.0f - phi) * globalBestPosition[dim];

        float u = rngFloat01();
        if (u < 1.0e-6f) u = 1.0e-6f; /* ln(1/u) monotone in u. */

        float step = QPSO_BETA * fabsf(meanBest[dim] - position[particle][dim]) *
                     logf(1.0f / u);

        position[particle][dim] =
            (rngFloat01() < 0.5f) ? (attractor + step) : (attractor - step);

        if (position[particle][dim] > 1.0f) position[particle][dim] = 1.0f;
        if (position[particle][dim] < 0.0f) position[particle][dim] = 0.0f;

        binary[dim] = (position[particle][dim] > 0.5f) ? 1 : 0;
      }

      float h = quboEnergy(binary);

      if (h < personalBestEnergy[particle] - 1.0e-6f) {
        personalBestEnergy[particle] = h;
        for (uint8_t dim = 0; dim < 4; dim++) {
          personalBest[particle][dim] = position[particle][dim];
        }
      }

      if (h < globalBestEnergy - 1.0e-6f) {
        globalBestEnergy = h;
        for (uint8_t dim = 0; dim < 4; dim++) {
          globalBestPosition[dim] = position[particle][dim];
          globalBestVector[dim] = binary[dim];
        }
      }
    }
  }

  for (uint8_t i = 0; i < 4; i++) best[i] = globalBestVector[i];
  bestEnergy = quboEnergy(globalBestVector);
  elapsedUs = micros() - startUs;
}

/* Physical constraint guard: a phase vector must be exactly one-hot. */
static void enforceSinglePhase(int vector[4]) {
  int ones = vector[0] + vector[1] + vector[2] + vector[3];
  if (ones == 1) return;

  float bestH = 1.0e9f;
  int bestPhase = 0;
  for (uint8_t phase = 0; phase < 4; phase++) {
    int candidate[4] = {0, 0, 0, 0};
    candidate[phase] = 1;
    float h = quboEnergy(candidate);
    if (h < bestH - 1.0e-6f) {
      bestH = h;
      bestPhase = (int)phase;
    }
  }
  for (uint8_t i = 0; i < 4; i++) vector[i] = (i == (uint8_t)bestPhase) ? 1 : 0;
}

static uint8_t vectorToPhase(const int vector[4]) {
  for (uint8_t i = 0; i < 4; i++) {
    if (vector[i]) return i;
  }
  return PHASE_CLEAR;
}

/* ==========================================================================
   SECTION 14 :: SERIAL REPORTING
   ========================================================================== */

static void printLane(uint8_t lane) {
  Serial.print(LANE_TAG[lane]);
  Serial.print(" d=");
  Serial.print(laneDistanceCm[lane], 1);
  Serial.print("cm q=");
  Serial.print((unsigned)laneQueue[lane]);
  Serial.print(" v=");
  Serial.print(laneSpeedMps[lane], 2);
  Serial.print("m/s w=");
  Serial.print(laneWeight[lane], 2);
}

static void printVector(const int vector[4]) {
  Serial.print('[');
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(vector[i]);
    if (i < 3) Serial.print(',');
  }
  Serial.print(']');
}

static void printBitmask(const uint8_t bits[4]) {
  Serial.print('[');
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print((unsigned)bits[i]);
    if (i < 3) Serial.print(',');
  }
  Serial.print(']');
}

static void reportCycle(uint32_t totalUs) {
  Serial.println();
  Serial.print("--- Q-FLOW R1 | UNO R4 WiFi | cycle ");
  Serial.print(cycleCount);
  Serial.print(" | t=");
  Serial.print(millis());
  Serial.println(" ms ---");

  Serial.print("[SENS] ");
  printLane(LANE_N);
  Serial.print(" | ");
  printLane(LANE_S);
  Serial.print(" | ");
  printLane(LANE_E);
  Serial.print(" | ");
  printLane(LANE_W);
  Serial.println();

  Serial.print("[NET ] wifi=");
  if (wifiState == WIFI_ONLINE) {
    Serial.print("up ip=");
    printIpAddress(WiFi.localIP());
  } else if (wifiState == WIFI_CONNECTING) {
    Serial.print("connecting");
  } else {
    Serial.print("offline");
  }
  Serial.print(" udp=");
  Serial.print((unsigned)UDP_INGRESS_PORT);
  Serial.print(" rx=");
  Serial.print(remotePacketCount);
  Serial.print(" age=");
  if (lastRemoteMs == 0) {
    Serial.print("none");
  } else {
    Serial.print(millis() - lastRemoteMs);
    Serial.print("ms");
  }
  Serial.println();

  Serial.print("[QUBO] c=[");
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(c[i], 2);
    if (i < 3) Serial.print(',');
  }
  Serial.print("] P1=");
  Serial.print(P1_CONFLICT_PENALTY, 1);
  Serial.print(" P2=");
  Serial.print(P2_SWITCH_PENALTY, 1);
  Serial.print(" prev=");
  Serial.println((unsigned)currentPhase);

  Serial.print("[SLV ] exact x=");
  printVector(lastExactVector);
  Serial.print(" H=");
  Serial.print(lastExactEnergy, 3);
  Serial.print(" t=");
  Serial.print(lastExactUs);
  Serial.println("us");

  Serial.print("[SLV ] qpso  x=");
  printVector(lastQpsoVector);
  Serial.print(" H=");
  Serial.print(lastQpsoEnergy, 3);
  Serial.print(" t=");
  Serial.print(lastQpsoUs);
  Serial.print("us ");
  Serial.print((unsigned)QPSO_PARTICLES);
  Serial.print("p/");
  Serial.print((unsigned)QPSO_ITERATIONS);
  Serial.print("i solver=");
  Serial.println(lastSolverUsedQpso ? "QPSO" : "EXACT");

  Serial.print("[ACT ] phase=");
  Serial.print((unsigned)currentPhase);
  Serial.print(" ");
  Serial.print(PHASE_NAME[currentPhase & 0x03]);
  Serial.print(" bitmask=");
  printBitmask(currentBitmask);
  Serial.print(" D2=");
  Serial.print(digitalRead(RELAY_NS_GREEN_PIN));
  Serial.print(" D3=");
  Serial.print(digitalRead(RELAY_EW_GREEN_PIN));
  Serial.print(" D4=");
  Serial.print(digitalRead(RELAY_NS_LEFT_PIN));
  Serial.print(" D5=");
  Serial.print(digitalRead(RELAY_CLEAR_PIN));
  Serial.print(" level=");
#if RELAY_ACTIVE_LOW
  Serial.println("active-LOW");
#else
  Serial.println("active-HIGH");
#endif

  if (clearanceActive) {
    Serial.print("[ACT ] clearance running, pending phase ");
    Serial.print((unsigned)pendingPhase);
    Serial.print(" in ");
    Serial.print((int32_t)(clearanceEndsMs - millis()));
    Serial.println(" ms");
  }

  Serial.print("[TIME] cycle=");
  Serial.print(totalUs);
  Serial.print("us solve=");
  Serial.print(lastExactUs + lastQpsoUs);
  Serial.println("us");
}

static void printBanner(void) {
  Serial.println();
  Serial.println("=====================================================");
  Serial.println(" Q-FLOW :: ROLE 1 :: ARDUINO UNO R4 WIFI :: STANDALONE");
  Serial.println(" 4-phase QUBO + exact enumeration + QPSO, D2..D5 relays");
  Serial.println("=====================================================");
  Serial.print(" Relay pins      : D");
  Serial.print(RELAY_NS_GREEN_PIN);
  Serial.print(", D");
  Serial.print(RELAY_EW_GREEN_PIN);
  Serial.print(", D");
  Serial.print(RELAY_NS_LEFT_PIN);
  Serial.print(", D");
  Serial.println(RELAY_CLEAR_PIN);
  Serial.print(" Ultrasonic pins : trig D");
  Serial.print(TRIG_N_PIN);
  Serial.print("/D");
  Serial.print(TRIG_E_PIN);
  Serial.print(" echo D");
  Serial.print(ECHO_N_PIN);
  Serial.print("/D");
  Serial.println(ECHO_E_PIN);
  Serial.print(" Relay logic     : ");
#if RELAY_ACTIVE_LOW
  Serial.println("active-LOW (RELAY_ACTIVE_LOW = 1)");
#else
  Serial.println("active-HIGH (RELAY_ACTIVE_LOW = 0)");
#endif
  Serial.print(" Cycle timing    : sensors ");
  Serial.print(SENSOR_INTERVAL_MS);
  Serial.print(" ms, optimise ");
  Serial.print(OPTIMISE_INTERVAL_MS);
  Serial.print(" ms, clearance ");
  Serial.print(CLEARANCE_MS);
  Serial.println(" ms");
  Serial.print(" Penalties       : P1=");
  Serial.print(P1_CONFLICT_PENALTY, 1);
  Serial.print(" P2=");
  Serial.print(P2_SWITCH_PENALTY, 1);
  Serial.print("  QPSO ");
  Serial.print((unsigned)QPSO_PARTICLES);
  Serial.print("p/");
  Serial.print((unsigned)QPSO_ITERATIONS);
  Serial.print("i beta=");
  Serial.println(QPSO_BETA, 2);
  Serial.print(" UDP ingress     : :");
  Serial.print(UDP_INGRESS_PORT);
  if (wifiEnabled) {
    Serial.print(" on SSID \"");
    Serial.print(WIFI_SSID);
    Serial.println("\"");
  } else {
    Serial.println(" disabled (WIFI_SSID empty -> offline bench mode)");
  }
  Serial.println("=====================================================");
}

/* ==========================================================================
   SECTION 15 :: PHASE TRANSITION / CLEARANCE
   ========================================================================== */

static void requestPhase(uint8_t targetPhase, uint32_t now) {
  targetPhase &= 0x03;

  if (targetPhase == currentPhase) {
    return; /* nothing to do, no chattering */
  }

  /* Minimum green hold: do not switch away from a green phase within 5 s,
     unless the target phase has been starved for more than 45 s. */
  bool currentIsGreen = (currentPhase == PHASE_NS_GREEN ||
                         currentPhase == PHASE_EW_GREEN ||
                         currentPhase == PHASE_NS_LEFT);
  if (currentIsGreen && (now - phaseStartMs) < MIN_GREEN_MS) {
    bool starved = (now - lastActiveMs[targetPhase]) >= MAX_RED_MS;
    if (!starved) {
      return; /* hold the current green a bit longer */
    }
  }

  /* Every change of allocation passes through the all-red clearance interval,
     which is what makes NS <-> EW and left-turn transitions conflict-free. */
  pendingPhase = targetPhase;
  applyPhaseBits(PHASE_CLEAR);
  ledRender(PHASE_CLEAR);
  clearanceActive = true;
  clearanceEndsMs = now + CLEARANCE_MS;

  Serial.print("[CLR ] all-red ");
  Serial.print(CLEARANCE_MS);
  Serial.print(" ms before phase ");
  Serial.print((unsigned)targetPhase);
  Serial.print(" (");
  Serial.print(PHASE_NAME[targetPhase]);
  Serial.println(")");
}

static void serviceClearance(uint32_t now) {
  if (!clearanceActive) return;
  if ((int32_t)(now - clearanceEndsMs) < 0) return;

  clearanceActive = false;
  currentPhase = pendingPhase;
  applyPhaseBits(currentPhase);
  ledRender(currentPhase);

  phaseStartMs = now;
  lastActiveMs[currentPhase] = now;

  Serial.print("[CLR ] clearance done -> phase ");
  Serial.print((unsigned)currentPhase);
  Serial.print(" ");
  Serial.println(PHASE_NAME[currentPhase & 0x03]);
}

/* ==========================================================================
   SECTION 16 :: ONE OPTIMIZATION CYCLE
   ========================================================================== */

static void runOptimisationCycle(uint32_t now) {
  uint32_t cycleStartUs = micros();
  cycleCount++;

  /* 1. Formulate the QUBO for the live telemetry and the physical phase. */
  buildQubo(currentPhase);

  /* 2. Both solvers, both timed. */
  solveQUBOExact(lastExactVector, lastExactEnergy, lastExactUs, currentPhase);
  solveQPSO(lastQpsoVector, lastQpsoEnergy, lastQpsoUs);

  /* The guard can rewrite a vector, so re-price both afterwards: a printed
     energy has to belong to the printed vector. */
  enforceSinglePhase(lastExactVector);
  enforceSinglePhase(lastQpsoVector);
  lastExactEnergy = quboEnergy(lastExactVector);
  lastQpsoEnergy = quboEnergy(lastQpsoVector);

  /* 3. Actuate the QPSO answer only when it is bit-for-bit the exact optimum.
     An equal energy on a different phase would otherwise drive a different
     light from the exhaustive search and chatter against its tie-break; the
     exact search is exhaustive, so falling back to it is always optimal. */
  bool qpsoMatchesExact = true;
  for (uint8_t i = 0; i < 4; i++) {
    if (lastQpsoVector[i] != lastExactVector[i]) qpsoMatchesExact = false;
  }
  lastSolverUsedQpso = qpsoMatchesExact;

  int chosen[4];
  for (uint8_t i = 0; i < 4; i++) {
    chosen[i] = qpsoMatchesExact ? lastQpsoVector[i] : lastExactVector[i];
  }

  /* 4. Actuate through the clearance state machine. */
  uint8_t target = vectorToPhase(chosen);
  requestPhase(target, now);

  uint32_t totalUs = micros() - cycleStartUs;
  reportCycle(totalUs);
}

/* ==========================================================================
   SECTION 17 :: SETUP
   ========================================================================== */

void setup(void) {
  Serial.begin(115200);
  /* Bounded wait: a standalone board with no USB host must not hang here. */
  uint32_t serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart) < 1500) {
  }

  for (uint8_t k = 0; k < 4; k++) {
    pinMode(RELAY_PINS[k], OUTPUT);
  }
  allRelaysOff();

  pinMode(TRIG_N_PIN, OUTPUT);
  pinMode(ECHO_N_PIN, INPUT);
  pinMode(TRIG_E_PIN, OUTPUT);
  pinMode(ECHO_E_PIN, INPUT);
  digitalWrite(TRIG_N_PIN, LOW);
  digitalWrite(TRIG_E_PIN, LOW);

  matrix.begin();
  ledRender(PHASE_CLEAR);

  for (uint8_t lane = 0; lane < LANE_COUNT; lane++) {
    echoFilter[lane].count = 0;
    echoFilter[lane].writeIndex = 0;
    echoFilter[lane].average = SENSOR_MAX_CM;
    echoFilter[lane].rejectRun = 0;
    for (uint8_t s = 0; s < ECHO_FILTER_LEN; s++) echoFilter[lane].samples[s] = 0.0f;

    laneDistanceCm[lane] = SENSOR_MAX_CM;
    laneQueue[lane] = 0;
    laneSpeedMps[lane] = NOMINAL_SPEED_MPS;
    laneWeight[lane] =
        SEGMENT_LENGTH_M / (NOMINAL_SPEED_MPS + SPEED_EPSILON);

    remoteDistanceCm[lane] = SENSOR_MAX_CM;
    remoteSpeedMps[lane] = 0.0f;
    remoteHaveDistance[lane] = false;
    remoteHaveSpeed[lane] = false;

    lastExactVector[lane] = 0;
    lastQpsoVector[lane] = 0;
  }
  lastExactVector[3] = 1;
  lastQpsoVector[3] = 1;

  for (uint8_t i = 0; i < 4; i++) {
    c[i] = 0.0f;
    for (uint8_t j = 0; j < 4; j++) Q[i][j] = 0.0f;
  }
  buildQubo(PHASE_CLEAR);

  rngState ^= micros();
  if (rngState == 0) rngState = 0x9E3779B9u;

  wifiEnabled = (strlen(WIFI_SSID) > 0u);
  if (wifiEnabled) {
    wifiState = WIFI_DOWN;
    wifiNextAttemptMs = millis();
  } else {
    wifiState = WIFI_OFFLINE;
    Serial.println("[NET ] WIFI_SSID is empty: offline bench mode, local sensors only");
  }

  printBanner();

    /* Hardware watchdog (spec 6.6): reset on a hard hang.  Software timer kept
     as a secondary guard for cores without WDT.h. */
#if QFLOW_HAS_HW_WDT
  WDT.begin(WATCHDOG_TIMEOUT_MS);
#endif
  lastLoopMs = millis();

#if ENABLE_UART_RADAR
  Serial1.begin(9600);
#endif

  uint32_t now = millis();
  phaseStartMs = now;
  for (uint8_t p = 0; p < 4; p++) lastActiveMs[p] = now;
  lastSensorMs = now;
  lastOptimiseMs = now;
  sampleSensors(now);
  Serial.println("[BOOT] first sensor sweep complete, entering non-blocking loop");
}

/* ==========================================================================
   SECTION 18 :: LOOP (millis-scheduled, never blocks)
   ========================================================================== */

void loop(void) {
  uint32_t now = millis();

  /* Watchdog refresh / software fallback. */
#if QFLOW_HAS_HW_WDT
  WDT.refresh();
#endif
  if (lastLoopMs != 0 && (now - lastLoopMs) > WATCHDOG_TIMEOUT_MS) {
#if defined(SCB)
    /* Standard Cortex-M4 system reset (portable, no extra library). */
    SCB->AIRCR = 0x05FA0004;
#else
    /* No system-reset primitive available: drop to a safe all-off state. */
    allRelaysOff();
#endif
  }

  serviceWifi(now);
  serviceUdp(now);
  serviceClearance(now);
  servicePendingEast(now);
#if ENABLE_UART_RADAR
  serviceRadarUart(now);
#endif

  if ((now - lastSensorMs) >= SENSOR_INTERVAL_MS) {
    lastSensorMs = now;
    sampleSensors(now);
  }

  if ((now - lastOptimiseMs) >= OPTIMISE_INTERVAL_MS && !clearanceActive) {
    lastOptimiseMs = now;
    runOptimisationCycle(now);
  }

  lastLoopMs = now;
}
