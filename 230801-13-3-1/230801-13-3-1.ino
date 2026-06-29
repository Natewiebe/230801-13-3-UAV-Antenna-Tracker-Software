// ===============================
// Motor 1 Pins
// ===============================
const byte M1_DIR_PIN  = A0;
const byte M1_STEP_PIN = A1;
const byte M1_RC_PIN   = 2;

// ===============================
// Motor 2 Pins
// ===============================
const byte M2_DIR_PIN  = A2;
const byte M2_STEP_PIN = A3;
const byte M2_RC_PIN   = 3;

// ===============================
// RC Parameters
// ===============================
const int CENTER = 1500;
const int DEADBAND = 40;

// Speed limits
const int MIN_STEPS_PER_SEC = 50;
const int MAX_STEPS_PER_SEC = 1500;

// ===============================
// Motor 1 ISR Variables
// ===============================
volatile uint32_t m1PulseStart = 0;
volatile uint16_t m1PulseWidth = 1500;
volatile bool m1NewPulse = false;

// ===============================
// Motor 2 ISR Variables
// ===============================
volatile uint32_t m2PulseStart = 0;
volatile uint16_t m2PulseWidth = 1500;
volatile bool m2NewPulse = false;

// ===============================
// Step Timing Variables
// ===============================
unsigned long m1LastStepMicros = 0;
unsigned long m2LastStepMicros = 0;

unsigned long m1StepInterval = 0;
unsigned long m2StepInterval = 0;

// ===================================================
// Interrupt Service Routine - Channel 1 (D2)
// ===================================================
void rc1ISR()
{
  if (digitalRead(M1_RC_PIN))
  {
    m1PulseStart = micros();
  }
  else
  {
    m1PulseWidth = micros() - m1PulseStart;
    m1NewPulse = true;
  }
}

// ===================================================
// Interrupt Service Routine - Channel 2 (D3)
// ===================================================
void rc2ISR()
{
  if (digitalRead(M2_RC_PIN))
  {
    m2PulseStart = micros();
  }
  else
  {
    m2PulseWidth = micros() - m2PulseStart;
    m2NewPulse = true;
  }
}

void setup()
{
  pinMode(M1_DIR_PIN, OUTPUT);
  pinMode(M1_STEP_PIN, OUTPUT);

  pinMode(M2_DIR_PIN, OUTPUT);
  pinMode(M2_STEP_PIN, OUTPUT);

  pinMode(M1_RC_PIN, INPUT);
  pinMode(M2_RC_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(M1_RC_PIN), rc1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_RC_PIN), rc2ISR, CHANGE);

  Serial.begin(115200);
}

void loop()
{
  static uint16_t m1Value = 1500;
  static uint16_t m2Value = 1500;

  // Copy ISR data safely
  noInterrupts();

  if (m1NewPulse)
  {
    m1Value = m1PulseWidth;
    m1NewPulse = false;
  }

  if (m2NewPulse)
  {
    m2Value = m2PulseWidth;
    m2NewPulse = false;
  }

  interrupts();

  updateMotor(
    m1Value,
    M1_DIR_PIN,
    m1StepInterval
  );

  updateMotor(
    m2Value,
    M2_DIR_PIN,
    m2StepInterval
  );

  generateStep(
    M1_STEP_PIN,
    m1LastStepMicros,
    m1StepInterval
  );

  generateStep(
    M2_STEP_PIN,
    m2LastStepMicros,
    m2StepInterval
  );

  // Optional debug output
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint > 250)
  {
    lastPrint = millis();

    Serial.print("CH1: ");
    Serial.print(m1Value);

    Serial.print("   CH2: ");
    Serial.println(m2Value);
  }
}

// ===================================================
// Convert RC pulse to motor direction and speed
// ===================================================
void updateMotor(
  uint16_t rcValue,
  byte dirPin,
  unsigned long &stepInterval)
{
  if (rcValue < 900 || rcValue > 2100)
  {
    stepInterval = 0;
    return;
  }

  int error = (int)rcValue - CENTER;

  if (abs(error) < DEADBAND)
  {
    stepInterval = 0;
    return;
  }

  digitalWrite(dirPin, error > 0 ? HIGH : LOW);

  int magnitude = constrain(abs(error), DEADBAND, 500);

  int stepsPerSecond = map(
    magnitude,
    DEADBAND,
    500,
    MIN_STEPS_PER_SEC,
    MAX_STEPS_PER_SEC);

  stepInterval = 1000000UL / stepsPerSecond;
}

// ===================================================
// Generate STEP pulses
// ===================================================
void generateStep(
  byte stepPin,
  unsigned long &lastStepMicros,
  unsigned long stepInterval)
{
  if (stepInterval == 0)
    return;

  unsigned long now = micros();

  if (now - lastStepMicros >= stepInterval)
  {
    lastStepMicros = now;

    digitalWrite(stepPin, HIGH);
    delayMicroseconds(2);   // A4988 minimum pulse width
    digitalWrite(stepPin, LOW);
  }
}