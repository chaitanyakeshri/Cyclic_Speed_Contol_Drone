// Coaxial Drone with Cyclic Control - Corrected Version
// Upper motor: Single blade + counterweight with encoder feedback
// Lower motor: Normal propeller, counter-rotating
// THERE IS NO WARRANTY FOR THE SOFTWARE ...

#include <Wire.h>
#include <AS5600.h>

TwoWire I2Cone = TwoWire(0);
AS5600 encoder1(&I2Cone);

// Encoder variables
float bladeAzimuth_rad = 0.0;      // Current blade position in radians
float filteredAzimuth_rad = 0.0;   // Filtered for noise reduction
float angleOffset_deg = 0.0;       // Calibration offset (adjust if needed)
float phaseOffset_rad = 0.0;       // Phase compensation for mechanical lag (TUNE THIS!)

#include <ESP32Servo.h>

volatile float RatePitch, RateRoll, RateYaw;
float RateCalibrationPitch, RateCalibrationRoll, RateCalibrationYaw;
float AccXCalibration, AccYCalibration, AccZCalibration;

int ESCfreq = 500;

// Angle PID gains (outer loop)
float PAngleRoll = 2.0;
float PAnglePitch = 2.0;
float IAngleRoll = 0.5;
float IAnglePitch = 0.5;
float DAngleRoll = 0.007;
float DAnglePitch = 0.007;

// Rate PID gains (inner loop)
float PRateRoll = 0.625;
float IRateRoll = 2.1;
float DRateRoll = 0.0088;
float PRatePitch = 0.625;
float IRatePitch = 2.1;
float DRatePitch = 0.0088;
float PRateYaw = 4.0;
float IRateYaw = 3.0;
float DRateYaw = 0.0;

// CYCLIC CONTROL GAINS - START SMALL AND TUNE!
float k_cyclic_roll = 0.03;    // Cyclic authority for roll (start conservative)
float k_cyclic_pitch = 0.03;   // Cyclic authority for pitch (start conservative)
float torque_balance = 0.3;    // Bottom motor torque compensation factor

uint32_t LoopTimer;
float t = 0.004;  // Loop time: 4ms = 250Hz

Servo mot1;  // Upper motor (with cyclic)
Servo mot2;  // Lower motor (counter-rotating)

const int mot1_pin = 17;
const int mot2_pin = 5;

// Receiver variables
volatile uint32_t current_time;
volatile uint32_t last_channel_1 = 0, last_channel_2 = 0, last_channel_3 = 0;
volatile uint32_t last_channel_4 = 0, last_channel_5 = 0, last_channel_6 = 0;
volatile uint32_t timer_1, timer_2, timer_3, timer_4, timer_5, timer_6;
volatile int ReceiverValue[6];

const int channel_1_pin = 34;  // Roll
const int channel_2_pin = 35;  // Pitch
const int channel_3_pin = 32;  // Throttle
const int channel_4_pin = 33;  // Yaw
const int channel_5_pin = 25;
const int channel_6_pin = 26;

// PID variables
volatile float PtermRoll, ItermRoll, DtermRoll, PIDOutputRoll;
volatile float PtermPitch, ItermPitch, DtermPitch, PIDOutputPitch;
volatile float PtermYaw, ItermYaw, DtermYaw, PIDOutputYaw;

int ThrottleIdle = 1170;
int ThrottleCutOff = 1000;

volatile float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;
volatile float ErrorRateRoll, ErrorRatePitch, ErrorRateYaw;
volatile float InputRoll, InputThrottle, InputPitch, InputYaw;
volatile float PrevErrorRateRoll, PrevErrorRatePitch, PrevErrorRateYaw;
volatile float PrevItermRateRoll, PrevItermRatePitch, PrevItermRateYaw;

// Attitude estimation
volatile float AccX, AccY, AccZ;
volatile float AngleRoll, AnglePitch;
float complementaryAngleRoll = 0.0f;
float complementaryAnglePitch = 0.0f;

volatile float DesiredAngleRoll, DesiredAnglePitch;
volatile float ErrorAngleRoll, ErrorAnglePitch;
volatile float PrevErrorAngleRoll, PrevErrorAnglePitch;
volatile float PrevItermAngleRoll, PrevItermAnglePitch;

volatile float MotorInput1, MotorInput2;

// Convert AS5600 raw value to radians
// AS5600 returns 0-4095 for 0-360 degrees
float convertRawAngleToRadians(word rawAngle) {
  // 4096 counts = 2*PI radians
  // Each count = 2*PI/4096 = 0.00153398 radians
  float angle_rad = (float)rawAngle * (2.0 * PI / 4096.0);
  return angle_rad;
}

void channelInterruptHandler() {
  current_time = micros();
  
  if (digitalRead(channel_1_pin)) {
    if (last_channel_1 == 0) { last_channel_1 = 1; timer_1 = current_time; }
  } else if (last_channel_1 == 1) {
    last_channel_1 = 0; ReceiverValue[0] = current_time - timer_1;
  }
  
  if (digitalRead(channel_2_pin)) {
    if (last_channel_2 == 0) { last_channel_2 = 1; timer_2 = current_time; }
  } else if (last_channel_2 == 1) {
    last_channel_2 = 0; ReceiverValue[1] = current_time - timer_2;
  }
  
  if (digitalRead(channel_3_pin)) {
    if (last_channel_3 == 0) { last_channel_3 = 1; timer_3 = current_time; }
  } else if (last_channel_3 == 1) {
    last_channel_3 = 0; ReceiverValue[2] = current_time - timer_3;
  }
  
  if (digitalRead(channel_4_pin)) {
    if (last_channel_4 == 0) { last_channel_4 = 1; timer_4 = current_time; }
  } else if (last_channel_4 == 1) {
    last_channel_4 = 0; ReceiverValue[3] = current_time - timer_4;
  }
  
  if (digitalRead(channel_5_pin)) {
    if (last_channel_5 == 0) { last_channel_5 = 1; timer_5 = current_time; }
  } else if (last_channel_5 == 1) {
    last_channel_5 = 0; ReceiverValue[4] = current_time - timer_5;
  }
  
  if (digitalRead(channel_6_pin)) {
    if (last_channel_6 == 0) { last_channel_6 = 1; timer_6 = current_time; }
  } else if (last_channel_6 == 1) {
    last_channel_6 = 0; ReceiverValue[5] = current_time - timer_6;
  }
}


double boxFunction(double x, double phi) {
  double val = cos(x / 2.0 + phi) * ((sin(x / 2.0 + phi) >= 0) ? 1.0 : -1.0);
  double B = (1.0 + tanh(50.0 * val)) / 2.0 - 0.5;
  return B;
}



void setupIMUonce() {
  Wire.setClock(400000);
  Wire.begin();
  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
}

void readIMU() {
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();
  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x8);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t GyroX = Wire.read() << 8 | Wire.read();
  int16_t GyroY = Wire.read() << 8 | Wire.read();
  int16_t GyroZ = Wire.read() << 8 | Wire.read();
  RateRoll = (float)GyroX / 65.5;
  RatePitch = (float)GyroY / 65.5;
  RateYaw = (float)GyroZ / 65.5;
  AccX = (float)AccXLSB / 4096.0;
  AccY = (float)AccYLSB / 4096.0;
  AccZ = (float)AccZLSB / 4096.0;
}

void setup(void) {
  Serial.begin(115200);

  // Initialize encoder I2C
  I2Cone.begin(4, 16);  // SDA1, SCL1 for encoder 1
  delay(100);

  Serial.println(">>> Coaxial Cyclic Drone Starting <<<");
  
  // Check encoder magnet detection
  if (encoder1.detectMagnet() == 0) {
    while (1) {
      if (encoder1.detectMagnet() == 1) {
        Serial.print("Magnet detected. Magnitude: ");
        Serial.println(encoder1.readMagnitude());
        break;
      } else {
        Serial.println("ERROR: Cannot detect magnet on encoder!");
      }
      delay(1000);
    }
  }
  Serial.println("Encoder initialized successfully.");

  // LED blink pattern (startup indicator)
  int led_time = 100;
  pinMode(2, OUTPUT);
  for (int i = 0; i < 6; i++) {
    digitalWrite(2, LOW); delay(led_time);
    digitalWrite(2, HIGH); delay(led_time);
  }
  digitalWrite(2, LOW);

  // Setup receiver pins
  pinMode(channel_1_pin, INPUT_PULLUP);
  pinMode(channel_2_pin, INPUT_PULLUP);
  pinMode(channel_3_pin, INPUT_PULLUP);
  pinMode(channel_4_pin, INPUT_PULLUP);
  pinMode(channel_5_pin, INPUT_PULLUP);
  pinMode(channel_6_pin, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(channel_1_pin), channelInterruptHandler, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channel_2_pin), channelInterruptHandler, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channel_3_pin), channelInterruptHandler, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channel_4_pin), channelInterruptHandler, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channel_5_pin), channelInterruptHandler, CHANGE);
  attachInterrupt(digitalPinToInterrupt(channel_6_pin), channelInterruptHandler, CHANGE);
  delay(100);

  setupIMUonce();

  // Setup ESC timers
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  delay(1000);
  
  // Attach and configure motors
  mot1.attach(mot1_pin, 1000, 2000);
  delay(200);
  mot1.setPeriodHertz(ESCfreq);
  delay(100);
  mot2.attach(mot2_pin, 1000, 2000);
  delay(200);
  mot2.setPeriodHertz(ESCfreq);
  delay(100);

  // Initialize motors to minimum throttle (ESC arming)
  mot1.writeMicroseconds(1000);
  mot2.writeMicroseconds(1000);

  delay(500);
  digitalWrite(2, HIGH);  // LED on = armed
  delay(500);
  digitalWrite(2, LOW);
  delay(500);

  // Calibration values (from your data)
  RateCalibrationRoll = 0.27;
  RateCalibrationPitch = -0.85;
  RateCalibrationYaw = -2.09;
  AccXCalibration = 0.03;
  AccYCalibration = 0.01;
  AccZCalibration = -0.07;

  LoopTimer = micros();
  
  Serial.println("Setup complete. Ready to fly!");
  Serial.println("TUNING GUIDE:");
  Serial.println("1. Start with k_cyclic = 0.03 (conservative)");
  Serial.println("2. If drone tilts wrong direction, adjust phaseOffset_rad by +/- PI/2");
  Serial.println("3. Increase k_cyclic if response too weak (max ~0.1)");
  Serial.println("4. Adjust torque_balance if yaw drift occurs");
}

void loop(void) {
  // ============================================
  // 1. READ SENSORS
  // ============================================
  readIMU();
  
  // Read encoder - get blade azimuth position
  word rawAngle = encoder1.readAngle();
  bladeAzimuth_rad = convertRawAngleToRadians(rawAngle);
  
  // Apply offset if encoder zero doesn't align with blade
  bladeAzimuth_rad -= (angleOffset_deg * DEG_TO_RAD);
  
  // Normalize to 0 to 2*PI
  if (bladeAzimuth_rad < 0) bladeAzimuth_rad += 2.0 * PI;
  if (bladeAzimuth_rad >= 2.0 * PI) bladeAzimuth_rad -= 2.0 * PI;
  
  // Low-pass filter to reduce encoder noise (alpha = 0.8 for faster response)
  float alpha = 0.8;
  filteredAzimuth_rad = alpha * filteredAzimuth_rad + (1.0 - alpha) * bladeAzimuth_rad;

  // ============================================
  // 2. APPLY IMU CALIBRATIONS
  // ============================================
  RateRoll -= RateCalibrationRoll;
  RatePitch -= RateCalibrationPitch;
  RateYaw -= RateCalibrationYaw;
  AccX -= AccXCalibration;
  AccY -= AccYCalibration;
  AccZ -= AccZCalibration;

  // ============================================
  // 3. ATTITUDE ESTIMATION
  // ============================================
  AngleRoll = atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 57.2958;   // rad to deg
  AnglePitch = -atan(AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 57.2958;

  // Complementary filter (99.1% gyro, 0.9% accel)
  complementaryAngleRoll = 0.991 * (complementaryAngleRoll + RateRoll * t) + 0.009 * AngleRoll;
  complementaryAnglePitch = 0.991 * (complementaryAnglePitch + RatePitch * t) + 0.009 * AnglePitch;
  
  // Limit angles to ±20 degrees for safety
  complementaryAngleRoll = constrain(complementaryAngleRoll, -20.0, 20.0);
  complementaryAnglePitch = constrain(complementaryAnglePitch, -20.0, 20.0);

  // ============================================
  // 4. RECEIVER INPUT MAPPING
  // ============================================
  DesiredAngleRoll = 0.1 * (ReceiverValue[0] - 1500);     // ±50° max
  DesiredAnglePitch = 0.1 * (ReceiverValue[1] - 1500);    // ±50° max
  InputThrottle = ReceiverValue[2];
  DesiredRateYaw = 0.15 * (ReceiverValue[3] - 1500);      // ±75°/s max

  // ============================================
  // 5. ANGLE PID (OUTER LOOP) - ROLL
  // ============================================
  ErrorAngleRoll = DesiredAngleRoll - complementaryAngleRoll;
  PtermRoll = PAngleRoll * ErrorAngleRoll;
  ItermRoll = PrevItermAngleRoll + (IAngleRoll * (ErrorAngleRoll + PrevErrorAngleRoll) * (t / 2.0));
  ItermRoll = constrain(ItermRoll, -400.0, 400.0);
  DtermRoll = DAngleRoll * ((ErrorAngleRoll - PrevErrorAngleRoll) / t);
  PIDOutputRoll = PtermRoll + ItermRoll + DtermRoll;
  PIDOutputRoll = constrain(PIDOutputRoll, -400.0, 400.0);
  DesiredRateRoll = PIDOutputRoll;
  PrevErrorAngleRoll = ErrorAngleRoll;
  PrevItermAngleRoll = ItermRoll;

  // ============================================
  // 6. ANGLE PID (OUTER LOOP) - PITCH
  // ============================================
  ErrorAnglePitch = DesiredAnglePitch - complementaryAnglePitch;
  PtermPitch = PAnglePitch * ErrorAnglePitch;
  ItermPitch = PrevItermAnglePitch + (IAnglePitch * (ErrorAnglePitch + PrevErrorAnglePitch) * (t / 2.0));
  ItermPitch = constrain(ItermPitch, -400.0, 400.0);
  DtermPitch = DAnglePitch * ((ErrorAnglePitch - PrevErrorAnglePitch) / t);
  PIDOutputPitch = PtermPitch + ItermPitch + DtermPitch;
  PIDOutputPitch = constrain(PIDOutputPitch, -400.0, 400.0);
  DesiredRatePitch = PIDOutputPitch;
  PrevErrorAnglePitch = ErrorAnglePitch;
  PrevItermAnglePitch = ItermPitch;

  // ============================================
  // 7. RATE PID (INNER LOOP)
  // ============================================
  
  // Rate errors
  ErrorRateRoll = DesiredRateRoll - RateRoll;
  ErrorRatePitch = DesiredRatePitch - RatePitch;
  ErrorRateYaw = DesiredRateYaw - RateYaw;

  // Rate PID - Roll
  PtermRoll = PRateRoll * ErrorRateRoll;
  ItermRoll = PrevItermRateRoll + (IRateRoll * (ErrorRateRoll + PrevErrorRateRoll) * (t / 2.0));
  ItermRoll = constrain(ItermRoll, -400.0, 400.0);
  DtermRoll = DRateRoll * ((ErrorRateRoll - PrevErrorRateRoll) / t);
  PIDOutputRoll = PtermRoll + ItermRoll + DtermRoll;
  PIDOutputRoll = constrain(PIDOutputRoll, -400.0, 400.0);
  InputRoll = PIDOutputRoll;
  PrevErrorRateRoll = ErrorRateRoll;
  PrevItermRateRoll = ItermRoll;

  // Rate PID - Pitch
  PtermPitch = PRatePitch * ErrorRatePitch;
  ItermPitch = PrevItermRatePitch + (IRatePitch * (ErrorRatePitch + PrevErrorRatePitch) * (t / 2.0));
  ItermPitch = constrain(ItermPitch, -400.0, 400.0);
  DtermPitch = DRatePitch * ((ErrorRatePitch - PrevErrorRatePitch) / t);
  PIDOutputPitch = PtermPitch + ItermPitch + DtermPitch;
  PIDOutputPitch = constrain(PIDOutputPitch, -400.0, 400.0);
  InputPitch = PIDOutputPitch;
  PrevErrorRatePitch = ErrorRatePitch;
  PrevItermRatePitch = ItermPitch;

  // Rate PID - Yaw
  PtermYaw = PRateYaw * ErrorRateYaw;
  ItermYaw = PrevItermRateYaw + (IRateYaw * (ErrorRateYaw + PrevErrorRateYaw) * (t / 2.0));
  ItermYaw = constrain(ItermYaw, -400.0, 400.0);
  DtermYaw = DRateYaw * ((ErrorRateYaw - PrevErrorRateYaw) / t);
  PIDOutputYaw = PtermYaw + ItermYaw + DtermYaw;
  PIDOutputYaw = constrain(PIDOutputYaw, -400.0, 400.0);
  InputYaw = PIDOutputYaw;
  PrevErrorRateYaw = ErrorRateYaw;
  PrevItermRateYaw = ItermYaw;

  // ============================================
// 8. CYCLIC CONTROL MIXING (single box-based)
// ============================================

if (InputThrottle > 1800) InputThrottle = 1800;

// Effective azimuth (0–2π)
float effectiveAzimuth = filteredAzimuth_rad + phaseOffset_rad;
while (effectiveAzimuth < 0) effectiveAzimuth += 2.0 * PI;
while (effectiveAzimuth >= 2.0 * PI) effectiveAzimuth -= 2.0 * PI;

// Compute resultant cyclic amplitude and phase
float cyclicRollAmplitude  = k_cyclic_roll  * InputRoll;
float cyclicPitchAmplitude = k_cyclic_pitch * InputPitch;
float cyclicAmplitude = sqrt(sq(cyclicRollAmplitude) + sq(cyclicPitchAmplitude));
float phi = atan2(cyclicPitchAmplitude, cyclicRollAmplitude);  // phase shift for net direction

// Compute single box-based cyclic command
float B = boxFunction(effectiveAzimuth, phi);
float cyclicCommand = cyclicAmplitude * B;

// Apply to motors
MotorInput1 = InputThrottle + InputYaw + cyclicCommand;
MotorInput2 = InputThrottle - InputYaw - torque_balance * cyclicCommand;


  // ============================================
  // 9. MOTOR LIMITING AND SAFETY
  // ============================================
  
  // Hard limits
  MotorInput1 = constrain(MotorInput1, ThrottleIdle, 1999);
  MotorInput2 = constrain(MotorInput2, ThrottleIdle, 1999);

  // Safety: Disarm if throttle stick is low
  if (ReceiverValue[2] < 1030) {
    MotorInput1 = ThrottleCutOff;
    MotorInput2 = ThrottleCutOff;
    
    // Reset all integrators
    PrevErrorRateRoll = 0; PrevErrorRatePitch = 0; PrevErrorRateYaw = 0;
    PrevItermRateRoll = 0; PrevItermRatePitch = 0; PrevItermRateYaw = 0;
    PrevErrorAngleRoll = 0; PrevErrorAnglePitch = 0;
    PrevItermAngleRoll = 0; PrevItermAnglePitch = 0;
  }

  // ============================================
  // 10. SEND COMMANDS TO ESCs
  // ============================================
  mot1.writeMicroseconds((int)MotorInput1);
  mot2.writeMicroseconds((int)MotorInput2);

  // ============================================
  // 11. TELEMETRY (Reduced for serial plotter)
  // ============================================
  
  // For serial plotter - key variables only
  Serial.print(complementaryAngleRoll); Serial.print(",");
  Serial.print(complementaryAnglePitch); Serial.print(",");
  Serial.print(DesiredAngleRoll); Serial.print(",");
  Serial.print(DesiredAnglePitch); Serial.print(",");
  Serial.print((int)MotorInput1); Serial.print(",");
  Serial.print((int)MotorInput2); Serial.print(",");
  Serial.print(filteredAzimuth_rad * 57.2958); Serial.print(",");  // Azimuth in degrees
  Serial.println(cyclicCommand);

  // ============================================
  // 12. MAINTAIN LOOP TIMING
  // ============================================
  while (micros() - LoopTimer < (uint32_t)(t * 1000000UL)) { /* wait */ }
  LoopTimer = micros();
}