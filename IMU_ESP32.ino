// GloveBot
// Reads hand orientation from the BNO085 IMU and transmits
// arm and steering commands to the PSoC through XBee.

#include <Arduino.h>
#include <Adafruit_BNO08x_RVC.h>
#include <math.h>

// Glove identification (reprogrammed with L for either hand)
#define GLOVE_ID 'R'

// XBee UART pins
#define XBEE_RX RX
#define XBEE_TX TX

// IMU UART pins
#define IMU_RX SDA
#define IMU_TX -1

// timing for communication
#define SEND_INTERVAL 100
#define STALL_TIMEOUT 1000
#define RECOVERY_INTERVAL 3000
#define MAX_IMU_AGE 250

// Calibration parameters
#define CAL_MS 5000UL
#define CAL_TOLERANCE 30.0f

// IMU
Adafruit_BNO08x_RVC rvc;
BNO08x_RVC_Data heading;

// Reference angles for arm movement and steering
float refYaw = 0;
float refPitch = 0;
float steerRef = 0;

// Calibration status flags
bool zeroed = false;
bool steerReady = false;

// Initialized to zero for calibration
int pan = 90;
int tilt = 90;
int steerPan = 90;

// Used for debugging, recoveries occur when the IMU loses connection with ESP. Eventually reached 0!
unsigned long count = 0;
unsigned long recoveries = 0;
unsigned long seq = 0;

// Timing
unsigned long lastEvent = 0;
unsigned long lastSend = 0;
unsigned long lastPrint = 0;
unsigned long lastRecovery = 0;


// Angle normalization since not perfect 360
float normalizeAngle(float angle) {
  while (angle > 180.0f)
    angle -= 360.0f;

  while (angle < -180.0f)
    angle += 360.0f;

  return angle;
}


// I0MU angles get converted for between 0 to 18
int toCommand(float angle, float reference) {
  float relativeAngle = normalizeAngle(angle - reference);

  return constrain((int)roundf(90.0f + relativeAngle), 0, 180);
}


// Calibrate the neutral steering position over five seconds
void calibrate(float yaw, unsigned long now) {
  static unsigned long start = 0;
  static unsigned long samples = 0;

  static float anchor = 0;
  static float low = 0;
  static float high = 0;
  static float sum = 0;

  // Calculate angular displacement from the first sample
  float d = normalizeAngle(yaw - anchor);

  // identifies min and max after calibration
  if (d < low) low = d;
  if (d > high) high = d;

  // Restart calibration if movement is excessive or readings stop
  if (!samples ||
      high - low > 2 * CAL_TOLERANCE ||
      now - lastEvent > 100) {
    anchor = yaw;
    start = now;
    samples = 1;

    low = 0;
    high = 0;
    sum = 0;

    return;
  }

  // IMU readings
  sum += d;
  samples++;

  // Calculate average displacement after calibration period
  if (now - start >= CAL_MS && samples >= 10) {
    float mean = sum / samples;

    // High and low must be within +/- 30 degrees of the average
    if (high - mean > CAL_TOLERANCE ||
        mean - low > CAL_TOLERANCE) {
      samples = 0;
      Serial.println("Outside +/-30 degrees. Averaging again.");
      return;
    }

    // Store calibrated steering reference
    steerRef = normalizeAngle(anchor + mean);
    steerReady = true;

    Serial.printf("Steering ready. Reference yaw = %.1f\n", steerRef);
  }
}


// Initialize serial communication and IMU
void setup() {
  // USB serial monitor
  Serial.begin(115200);

  // BNO085 UART-RVC communication
  Serial2.begin(115200, SERIAL_8N1, IMU_RX, IMU_TX);

  // XBee UART communication
  Serial1.begin(115200, SERIAL_8N1, XBEE_RX, XBEE_TX);

  rvc.begin(&Serial2);

  // Initialize timestamps
  lastEvent = millis();
  lastSend = millis();
  lastPrint = millis();
  lastRecovery = millis();
}


// Main control loop
void loop() {
  // Read IMU orientation
  if (rvc.read(&heading)) {
    unsigned long now = millis();

    // Roll corresponds to hand tilt due to IMU mounting orientation (workshopped and placed in correct place accordingly)
    float yaw = heading.yaw;
    float pitch = heading.roll;

    // Set initial hand orientation as the neutral arm position
    if (!zeroed) {
      refYaw = yaw;
      refPitch = pitch;
      zeroed = true;
    }

    // Calculate arm pan and tilt commands
    pan = toCommand(yaw, refYaw);
    tilt = toCommand(pitch, refPitch);

    // Perform independent steering calibration
    if (!steerReady) {
      calibrate(yaw, now);
    }

    // Calculate steering command relative to calibrated position
    if (steerReady) {
      steerPan = toCommand(yaw, steerRef);
    }

    count++;
    lastEvent = now;
  }

  unsigned long now = millis();

  // Transmit commands through XBee every 100 ms (works best to improve and prevent timeouts)
  if (now - lastSend >= SEND_INTERVAL) {
    lastSend = now;

    // Ensure calibration is complete and IMU readings are recent
    if (steerReady && now - lastEvent <= MAX_IMU_AGE) {
      seq++;

      // packet sent to xbee
      Serial1.printf("%c,%d,%d,%d\r\n", GLOVE_ID, pan, tilt, steerPan);
    }
  }

  // Print diagnostic information once per second
  if (now - lastPrint >= 1000) {
    lastPrint = now;

    Serial.printf(
      "[R] %s | Arm=%d Tilt=%d Steer=%d | "
      "Readings/s=%lu Age=%lu Recoveries=%lu Sent=%lu\n",
      steerReady ? "READY" : "CALIBRATING",
      pan, tilt, steerPan, count, now - lastEvent, recoveries, seq
    );

    count = 0;
  }

  // Attempt recovery if the IMU stops providing readings (mainly used during debugging)
  if (now - lastEvent >= STALL_TIMEOUT &&
      now - lastRecovery >= RECOVERY_INTERVAL) {
    lastRecovery = now;
    recoveries++;

    // Clear remaining data from the UART buffer
    int buffered = Serial2.available();

    for (int i = 0; i < buffered; i++) {
      Serial2.read();
    }

    // Reinitialize UART-RVC communication
    rvc.begin(&Serial2);
    lastRecovery = millis();
  }
}