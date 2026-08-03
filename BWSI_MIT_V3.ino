/**
 * MIT BWSI
 * Dual-Channel Haptic & Visual Spatial Assistance Shirt
 *
 * Channel 1 (Left):  Mux Port 0 | Trig: A7 | Echo: A6 | NeoPixels 0-4
 * Channel 2 (Right): Mux Port 3 | Trig: A3 | Echo: A2 | NeoPixels 5-9
 *
 * Features:
 * - Interleaved ultrasonic sampling (eliminates ping interference)
 * - Independent 5-sample median filtering per channel
 * - DRV2605L auto-recovery on both channels
 * - Independent fixed 150ms buzz / variable pause timing per channel
 *
 * @Date Updated Jul 26, 2026
 */

#include <Adafruit_CircuitPlayground.h>
#include <Wire.h>
#include <Adafruit_DRV2605.h>

// MULTIPLEXER & DRIVER SETUP
#define PCA9546A_ADDRESS 0x70   // Address where to find the PCA9546A Multiplexer chip on the communication bus
const uint8_t MOTOR1_CHANNEL = 0; // Multiplexer Port for Left Motor
const uint8_t MOTOR2_CHANNEL = 3; // Multiplexer Port for Right Motor

Adafruit_DRV2605 drv; // DRV2605L Haptic Motor Driver

// HC-SR04 SENSOR 1 (LEFT) PINS
const int TRIG1_PIN = A7; // HC-SR04 Trigger pin
const int ECHO1_PIN = A6; // HC-SR04 Echo pin

// HC-SR04 SENSOR 2 (RIGHT) PINS
const int TRIG2_PIN = A3; // HC-SR04 Trigger pin
const int ECHO2_PIN = A2; // HC-SR04 Echo pin

// TIMING CONSTANTS
const unsigned long BUZZ_DURATION_MS  = 150;   // Fixed 150ms tap duration
const unsigned long INTERLEAVE_PING_MS = 30;   // Ping swap delay (prevents sound overlap)
const unsigned long DRIVER_REFRESH_MS  = 3000; // Heartbeat refresh to prevent frozen motors

// SYSTEM STATE TRACKING
unsigned long lastPingTime = 0;
unsigned long lastDriverRefreshTime = 0;

uint8_t currentSensorToPing = 1; // Alternates between 1 and 2

// Channel 1 (Left) States
float distance1 = -1.0;
unsigned long lastBuzzStartTime1 = 0;
bool systemIsActive1 = false;

// Channel 2 (Right) States
float distance2 = -1.0;
unsigned long lastBuzzStartTime2 = 0;
bool systemIsActive2 = false;

/**
* Helper function to switch active port on PCA9546A Multiplexer
* The PCA9546A multiplexer only has 4 ports (numbered 0 through 3)
* The PCA9546A controls its 4 output channels using a single 8-bit register where each bit represents one channel:
*   Bit 0 = Channel 0
*   Bit 1 = Channel 1
*   Bit 2 = Channel 2
*   Bit 3 = Channel 3
*/
void tcaSelect(uint8_t channel) {
  if (channel > 3) return;

  Wire.beginTransmission(PCA9546A_ADDRESS); //Get ready for new configuration
  Wire.write(1 << channel);  // Set active based on the channel parameter
  Wire.endTransmission();  //The PCA9546A flips its internal electronic switch, and connects the microcontroller directly to that channel's motor driver.
}

/**
 * Initialize a DRV2605L motor driver on a specific multiplexer port
 */
void initHapticDriverOnPort(uint8_t port) {
  tcaSelect(port);
  drv.begin();
  drv.selectLibrary(1);               // ERM Library
  drv.setMode(DRV2605_MODE_REALTIME); // Direct power control mode
}

void setup() {
  Serial.begin(9600);

  CircuitPlayground.begin();
  CircuitPlayground.clearPixels();

  Wire.begin(); // initialize the communication bus on the Circuit Playground Express.

  // Initialize both haptic channels
  initHapticDriverOnPort(MOTOR1_CHANNEL); // Configures Left DRV2605L on Mux Port MOTOR1_CHANNEL(0)
  initHapticDriverOnPort(MOTOR2_CHANNEL); // Configures Left DRV2605L on Mux Port MOTOR2_CHANNEL(3)

  // Configure Sensor 1 Pins
  pinMode(TRIG1_PIN, OUTPUT);
  pinMode(ECHO1_PIN, INPUT);
  digitalWrite(TRIG1_PIN, LOW);

  // Configure Sensor 2 Pins
  pinMode(TRIG2_PIN, OUTPUT);
  pinMode(ECHO2_PIN, INPUT);
  digitalWrite(TRIG2_PIN, LOW);

  Serial.println("Dual-Zone Spatial Assistive Shirt Ready!");
}

void loop() {
  unsigned long currentMillis = millis();

  // 1. AUTO-RECOVERY HEARTBEAT (Refreshes modes on both DRVs every 3 seconds)
  //    it forcefully re-asserts Real-Time Playback (RTP) mode on both DRV2605L chips.
  if (currentMillis - lastDriverRefreshTime >= DRIVER_REFRESH_MS) {
    lastDriverRefreshTime = currentMillis; // Reset timer for driver refresh
    
    tcaSelect(MOTOR1_CHANNEL);          // Point multiplexer to Motor1 driver
    drv.setMode(DRV2605_MODE_REALTIME); // Force Motor1 driver back into realtime mode

    tcaSelect(MOTOR2_CHANNEL);          // Point multiplexer to Motor2 driver
    drv.setMode(DRV2605_MODE_REALTIME); // Force Motor2 driver back into realtime mode
  }

  // 2. GET DISTANCE (Every 30ms, alternate sensors)
  if (currentMillis - lastPingTime >= INTERLEAVE_PING_MS) {

    lastPingTime = currentMillis; //Reset ping timer

    // Decide which sensor to measure distance
    // Get calculated distance for selected sensor
    // Use Median of last 5 measurements from that sensor as real distance 
    if (currentSensorToPing == 1) {
      float lastDistanceFromSensor = calculateDistanceCM(TRIG1_PIN, ECHO1_PIN);
      distance1 = getMedianDistanceCh1(lastDistanceFromSensor); //get median to filter noise
      currentSensorToPing = 2; // Next turn ping Sensor 2
    } else {
      float lastDistanceFromSensor = calculateDistanceCM(TRIG2_PIN, ECHO2_PIN);
      distance2 = getMedianDistanceCh2(lastDistanceFromSensor); //get median to filter noise
      currentSensorToPing = 1; // Next turn ping Sensor 1
    }

    // Logging output to debug 
    Serial.print("Left: ");
    Serial.print(distance1);
    Serial.print(" cm | Right: ");
    Serial.print(distance2);
    Serial.println(" cm");
  }

  // 3. PROCESS HAPTIC & VISUAL LOGIC FOR BOTH CHANNELS
  processChannel(1, distance1, lastBuzzStartTime1, systemIsActive1, currentMillis);
  processChannel(2, distance2, lastBuzzStartTime2, systemIsActive2, currentMillis);
}

/**
 * Handles pulse cadence for a given channel
 */
void processChannel(uint8_t channel, float distance, unsigned long &lastBuzzTime, bool &isActive, unsigned long currentMillis) {
  
  // get the pause required between buzzes related to distance
  long pauseGap = calculatePauseGap(distance);

  // CASE 1: Out of range (> 100cm or invalid) -> Turn OFF
  if (pauseGap == -1) {
    if (isActive) {
      stopFeedback(channel, isActive);
    }
  }
  // CASE 2: Danger Zone (< 10cm) -> Solid continuous warning buzz
  else if (pauseGap == 0) {
    if (!isActive) {
      startFeedback(channel, isActive);
    }
  }
  // CASE 3: Proximity Cadence (10cm to 100cm)
  else {
    unsigned long elapsed = currentMillis - lastBuzzTime;
    unsigned long totalCycle = BUZZ_DURATION_MS + pauseGap;

    if (elapsed >= totalCycle) {
      lastBuzzTime = currentMillis;
      elapsed = 0;
    }

    if (elapsed < BUZZ_DURATION_MS) {
      if (!isActive) {
        startFeedback(channel, isActive);
      }
    } else {
      if (isActive) {
        stopFeedback(channel, isActive);
      }
    }
  }
}

/**
 * CALCULATE PAUSE GAP TIMING (100cm Cutoff)
 * Calculates the silence delay (pause gap) between haptic pulses based on object distance.

 * As an obstacle gets closer, the pause duration between motor pulses gets smaller, 
 * creating a progressively faster buzz rate until it becomes continuous.
 * 
 * Returns The required off-time in milliseconds, or -1 if outside active zone.
 */
long calculatePauseGap(float distanceInCm) {
  if (distanceInCm <= 0 || distanceInCm > 100.0) {
    return -1; // Out of range (> 100cm)
  }

  if (distanceInCm > 75)  return 1200; // 75cm - 100cm : 1.20s pause
  if (distanceInCm > 50)  return 700;  // 50cm - 75cm  : 0.70s pause
  if (distanceInCm > 25)  return 350;  // 25cm - 50cm  : 0.35s pause
  if (distanceInCm > 10)  return 120;  // 10cm - 25cm  : 0.12s pause

  return 0; // < 10cm : Solid continuous buzz
}

/**
 * Turn motor ON & light corresponding NeoPixel zone (Green)
 */
void startFeedback(uint8_t channel, bool &isActive) {
  uint8_t muxPort = (channel == 1) ? MOTOR1_CHANNEL : MOTOR2_CHANNEL;
  tcaSelect(muxPort);
  drv.setMode(DRV2605_MODE_REALTIME);
  drv.setRealtimeValue(127); // 100% power output

  // Light up corresponding NeoPixel half
  int startPixel = (channel == 1) ? 0 : 5;
  int endPixel   = (channel == 1) ? 4 : 9;

  for (int i = startPixel; i <= endPixel; i++) {
    CircuitPlayground.setPixelColor(i, 0, 255, 0);
  }

  isActive = true;
}

/**
 * Turn motor OFF & clear corresponding NeoPixel zone
 */
void stopFeedback(uint8_t channel, bool &isActive) {
  uint8_t muxPort = (channel == 1) ? MOTOR1_CHANNEL : MOTOR2_CHANNEL;
  tcaSelect(muxPort);
  drv.setRealtimeValue(0); // Cut motor power

  // Turn off corresponding NeoPixel half
  int startPixel = (channel == 1) ? 0 : 5;
  int endPixel   = (channel == 1) ? 4 : 9;

  for (int i = startPixel; i <= endPixel; i++) {
    CircuitPlayground.setPixelColor(i, 0);
  }

  isActive = false;
}


/*
 * CALCULATE DISTANCE FROM SPEED OF SOUND:
 * 1. Speed of sound in air is approximately 343 meters per second (34,300 cm/s).
 * 2. In microseconds, this is: 34,300 cm / 1,000,000 microseconds = 0.0343 cm/microseconds.
 * 3. The sensor measures round-trip time (out to target and back to echo pin).
 * 4. Therefore: Distance = (Pulse Duration * 0.0343) / 2
 * 5. If nothing is detected within the pulse timeout period, duration is 0, so the function returns -1.
 */
float calculateDistanceCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 10000); // 10ms timeout (~170 cm max reach)

  if (duration == 0) return -1.0; // Nothing in range

  return (duration * 0.0343) / 2.0;
}

/**
 * Channel 1 Median Filter
 * On every call:
 *   1. The newest value overwrites the oldest measurement in the history.
 *   2. A local copy of the history is made to preserve historical data.
 *   3. Sort algorithm sorts the copy in ascending order.
 *   4. The middle element (index 2) of sorted measurements is returned as the median distance.
 */
float getMedianDistanceCh1(float newValue) {

  // Initialize history to keep last 5 measurement in memory. initial values when start is -1
  static float measurementsHistory[5] = { -1, -1, -1, -1, -1 };
  static int index = 0;

  // Put new value into history by overriding the oldest
  measurementsHistory[index] = newValue;
  index = (index + 1) % 5;
  
  // get a copy of the history. We will make changes on the copy and so not touch actual
  float sorted[5];
  for (int i = 0; i < 5; i++) sorted[i] = measurementsHistory[i];

  // sort the copied buffer with insertion sort algorithm
  // insertion sort is very fast with small number of elements
  for (int i = 1; i < 5; i++) {
    float key = sorted[i];
    int j = i - 1;

    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  // return middle one as median
  return sorted[2];
}

/**
 * Channel 2 Median Filter
 * On every call:
 *   1. The newest value overwrites the oldest measurement in the history.
 *   2. A local copy of the history is made to preserve historical data.
 *   3. Sort algorithm sorts the copy in ascending order.
 *   4. The middle element (index 2) of sorted measurements is returned as the median distance.
 */
float getMedianDistanceCh2(float newValue) {

  // Initialize history to keep last 5 measurement in memory. initial values when start is -1
  static float measurementsHistory[5] = { -1, -1, -1, -1, -1 };
  static int index = 0;
  
  // Put new value into history by overriding the oldest
  measurementsHistory[index] = newValue;
  index = (index + 1) % 5;

  // get a copy of the history. We will make changes on the copy and so not touch actual
  float sorted[5];
  for (int i = 0; i < 5; i++) sorted[i] = measurementsHistory[i];

  // sort the copied history with insertion sort algorithm
  // insertion sort is very fast with small number of elements
  for (int i = 1; i < 5; i++) {
    float key = sorted[i];
    int j = i - 1;

    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }

  // return middle one as median
  return sorted[2];
}
