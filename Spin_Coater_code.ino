// === Pin Definitions ===
#define ENCODER_PIN 26
#define ENCODER_N   2
#define PWM_PIN     16
#define CHANNEL_ESC 1  // PWM channel used for ESC

// === Button Pins ===
#define BUTTON1 4
#define BUTTON2 27
#define BUTTON3 13

// === Libraries ===
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeMonoBold9pt7b.h> // Ensure this font is properly imported

// === Display ===
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// === Button Timing ===
unsigned long lastPress1 = 0;
unsigned long lastPress2 = 0;
unsigned long lastPress3 = 0;
const int debounceTime = 400;

// === State Machine ===
enum SystemState {
  SETUP_SCREEN,
  PRE_SPIN_DELAY,
  ACCELERATING_STAGE1,
  HOLDING_STAGE1,
  ACCELERATING_STAGE2,
  HOLDING_STAGE2,
  DECELERATING,
  ABORTDECEL
};
SystemState currentState = SETUP_SCREEN;

// == Enum for setup menu ==
enum SetupMenuSelection {
  SELECT_TARGET_RPM_STAGE1,
  SELECT_HOLD_DURATION_STAGE1,
  SELECT_ACCELERATION_RATE_STAGE1,
  SELECT_TARGET_RPM_STAGE2,
  SELECT_HOLD_DURATION_STAGE2,
  SELECT_ACCELERATION_RATE_STAGE2,
  SELECT_DECELERATION_RATE, 
  NUM_MENU_ITEMS            // This should always be the last item
};
SetupMenuSelection currentMenuSelection = SELECT_TARGET_RPM_STAGE1;

// == Pre-spin delay settings ==
unsigned long delayStartTime = 0;
const unsigned long preSpinDelayDuration = 5000;

// === Ramp Settings ===
float currentRampRPM = 0;
float RAMP_STEP_RPM_PER_SEC_STAGE1 = 600; // programmable
float RAMP_STEP_RPM_PER_SEC_STAGE2 = 0; // programmable
float RAMP_STEP_RPM_PER_SEC_DECEL = 600; // programmable
const unsigned long ABORT_RAMP_STEP_RPM_PER_SEC = 4000; 
const unsigned long RAMP_UPDATE_INTERVAL_MS = 30; 
unsigned long lastRampUpdateTime = 0;

//== ABORT Timer Settings===
const unsigned long ABORT_TIMEOUT_MS = 2000; // 2 seconds (adjust as needed)
unsigned long abortStartTime = 0;

// === Hold Timer Settings ===
unsigned long holdStartTime = 0;
unsigned long HOLD_DURATION_MS_STAGE1 = 10000;
unsigned long HOLD_DURATION_MS_STAGE2 = 0;
bool holdingTimerActive = false;

// === RPM Tolerance for Hold ===
const float RPM_TOLERANCE = 25;
const unsigned long PID_ENGAGE_DELAY_MS = 1000; // Start with 1.5 seconds, adjust as needed (1000-2000ms)**
unsigned long accelerationStartTime = 0; 

// === Encoder Timing ===
volatile unsigned long t1 = 0, t2 = 0, T = 0;
volatile bool MeasDone = false;
volatile unsigned long lastEncoderMicros = 0;

// === Motor & PID Control ===
int PWM_width_us = 1000;
int DutyCycle = 0;
float currentRPM = 0;
float targetRPM_Stage1 = 2000;
float targetRPM_Stage2 = 0;

float previous_error = 0;
float integral = 0;
float Kp = 0.005; // adjust as you need it in your setup
float Ki = 0.0000;
float Kd = 0.00;

// === Timing ===
const unsigned long motorInterval = 50;
const unsigned long displayInterval_spinStates = 100; // Interval for dynamic spin states
const unsigned long displayInterval_setupMenu = 200; // Slower interval for setup menu to reduce flicker
unsigned long previousDisplayTime = 0; // Shared timer for display updates
unsigned long previousMotorTime = 0;

// FIlter für rpm against read out noise==
bool motorJustStarted = true; 
const float RPM_FILTER_ALPHA = 0.3;

// === Interrupt Handler ===
void IRAM_ATTR INT0_ISR() {
  unsigned long now = micros();
  if (now - lastEncoderMicros < 2000) return;
  lastEncoderMicros = now;

  if (MeasDone) {
    t2 = now;
    T = t2 - t1;
    MeasDone = false;
  } else {
    t1 = now;
    MeasDone = true;
  }
}

// Function Prototypes
void Send_PWM_Signal(bool print);
void updateRPM();
void updatePWM_PID(float effectiveTargetRPM);
void updateDisplayInSpinStates();
void checkButtons();

void setup() {
  Serial.begin(115200);

  pinMode(ENCODER_PIN, INPUT);
  pinMode(BUTTON1, INPUT_PULLDOWN);
  pinMode(BUTTON2, INPUT_PULLDOWN);
  pinMode(BUTTON3, INPUT_PULLDOWN);

  ledcAttachChannel(PWM_PIN, 50, 16, CHANNEL_ESC);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), INT0_ISR, RISING);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    while (1);
  }

  display.clearDisplay();
  display.display(); 
}

void loop() {
  unsigned long now = millis();
  checkButtons();

  switch (currentState) {
    case SETUP_SCREEN:
      PWM_width_us = 1000;
      Send_PWM_Signal(false);

      if (now - previousDisplayTime > displayInterval_setupMenu) {
        previousDisplayTime = now;

        display.clearDisplay(); // Clear the  buffer
        display.setFont(&FreeMonoBold9pt7b);
        display.setTextColor(WHITE, BLACK); // Set text white with a black background

        display.setCursor(0, 20); // Position for the item name
        switch (currentMenuSelection) {
          case SELECT_TARGET_RPM_STAGE1:
            display.print("Target RPM S1:");
            display.setCursor(64, 40);
            display.print((int)targetRPM_Stage1);
            break;
          case SELECT_HOLD_DURATION_STAGE1:
            display.print("Hold Time S1:");
            display.setCursor(64, 40);
            display.print(HOLD_DURATION_MS_STAGE1 / 1000);
            break;
          case SELECT_ACCELERATION_RATE_STAGE1:
            display.print("Accel Rate S1:");
            display.setCursor(40, 40);
            display.print((int)RAMP_STEP_RPM_PER_SEC_STAGE1);
            display.print(" R/s");
            break;
          case SELECT_TARGET_RPM_STAGE2:
            display.print("Target RPM S2:");
            display.setCursor(64, 40);
            display.print((int)targetRPM_Stage2);
            break;
          case SELECT_HOLD_DURATION_STAGE2:
            display.print("Hold Time S2:");
            display.setCursor(64, 40);
            display.print(HOLD_DURATION_MS_STAGE2 / 1000);
            break;
          case SELECT_ACCELERATION_RATE_STAGE2:
            display.print("Accel Rate S2:");
            display.setCursor(40, 40);
            display.print((int)RAMP_STEP_RPM_PER_SEC_STAGE2);
            display.print(" R/s");
            break;
          case SELECT_DECELERATION_RATE: 
            display.print("Decel Rate:");
            display.setCursor(40, 40); // Adjust X-coordinate if needed for your font/display
            display.print((int)RAMP_STEP_RPM_PER_SEC_DECEL);
            display.print(" R/s");
            break;
        }
        display.display(); // Push updates to the OLED
      }
      break;

    case PRE_SPIN_DELAY:
      if (delayStartTime == 0) {
        delayStartTime = now;
        motorJustStarted = true;
        PWM_width_us = 1000;
        currentRPM = 0;
        currentRampRPM = 0;

        noInterrupts(); // Temporarily disable interrupts for atomic update
        t1 = 0;
        t2 = 0;
        T = 0;
        MeasDone = false;
        lastEncoderMicros = 0; // Reset this too
        interrupts();

        Send_PWM_Signal(false);
        Serial.println("Pre-spin delay started.");
        display.clearDisplay(); // Clear when entering new state
        display.display();      // Push the clear immediately
      }

      if (now - previousDisplayTime > displayInterval_spinStates) { // Use specific interval
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }

      if (now - delayStartTime >= preSpinDelayDuration) {
        currentRampRPM = currentRPM;
        currentState = ACCELERATING_STAGE1;
        lastRampUpdateTime = now;
        delayStartTime = 0;
        currentRPM = 0;

        PWM_width_us = 1110;
        Serial.println("Pre-spin delay finished. Starting acceleration to Stage 1.");
        display.clearDisplay(); // Clear when entering new state
        display.display();      // Push the clear immediately
      }
      break;

    case ACCELERATING_STAGE1:
      if (accelerationStartTime == 0) {
          accelerationStartTime = now; // Mark the start of acceleration for PID delay
      }

      if (now - lastRampUpdateTime >= RAMP_UPDATE_INTERVAL_MS) {
        lastRampUpdateTime = now;
        currentRampRPM += RAMP_STEP_RPM_PER_SEC_STAGE1 * (RAMP_UPDATE_INTERVAL_MS / 1000.0);
        if (currentRampRPM >= targetRPM_Stage1) {
          currentRampRPM = targetRPM_Stage1;
          currentState = HOLDING_STAGE1;
          holdStartTime = now;
          holdingTimerActive = true;
          Serial.println("Acceleration to Stage 1 complete. Entering HOLDING_STAGE1 state.");
          accelerationStartTime = 0; // Reset for next run
        }
      }

      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM();

        // --- Conditional PID Engagement ---
        // Apply a fixed kick PWM if within the initial delay, or if currentRPM is still very low but target isn't 0
        if ((now - accelerationStartTime < PID_ENGAGE_DELAY_MS) || (currentRPM < RPM_TOLERANCE && currentRampRPM > 0)) {
            PWM_width_us = 1115; // This is your starting kick, adjust if needed
            Send_PWM_Signal(false);
        } else {
            // PID takes over once delay is passed AND motor is showing signs of movement
            updatePWM_PID(currentRampRPM);
        }
      }
      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;

    case HOLDING_STAGE1:
      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM();
        updatePWM_PID(targetRPM_Stage1);
      }
      if (holdingTimerActive && (now - holdStartTime >= HOLD_DURATION_MS_STAGE1)) {
        if (targetRPM_Stage2 > targetRPM_Stage1) {
            currentRampRPM = currentRPM;
            currentState = ACCELERATING_STAGE2;
            lastRampUpdateTime = now;
            Serial.println("Hold duration Stage 1 expired. Starting acceleration to Stage 2.");
        } else {
            currentState = DECELERATING;
            lastRampUpdateTime = now;
            Serial.println("Hold duration Stage 1 expired. Stage 2 RPM not higher, beginning general deceleration.");
        }
        holdingTimerActive = false;
      }
      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;

    case ACCELERATING_STAGE2:
      if (now - lastRampUpdateTime >= RAMP_UPDATE_INTERVAL_MS) {
        lastRampUpdateTime = now;
        currentRampRPM += RAMP_STEP_RPM_PER_SEC_STAGE2 * (RAMP_UPDATE_INTERVAL_MS / 1000.0);
        if (currentRampRPM >= targetRPM_Stage2) {
          currentRampRPM = targetRPM_Stage2;
          currentState = HOLDING_STAGE2;
          holdStartTime = now;
          holdingTimerActive = true;
          Serial.println("Acceleration to Stage 2 complete. Entering HOLDING_STAGE2 state.");
        }
      }
      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM();
        updatePWM_PID(currentRampRPM);
      }
      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;

    case HOLDING_STAGE2:
      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM();
        updatePWM_PID(targetRPM_Stage2);
      }
      if (holdingTimerActive && (now - holdStartTime >= HOLD_DURATION_MS_STAGE2)) {
        currentState = DECELERATING;
        lastRampUpdateTime = now;
        holdingTimerActive = false;
        Serial.println("Hold duration Stage 2 expired. Entering DECELERATING state.");
      }
      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;

    case DECELERATING:
      if (now - lastRampUpdateTime >= RAMP_UPDATE_INTERVAL_MS) {
        lastRampUpdateTime = now;
        currentRampRPM -= RAMP_STEP_RPM_PER_SEC_DECEL * (RAMP_UPDATE_INTERVAL_MS / 1000.0); // Uses programmable value
        if (currentRampRPM <= 0) {
          currentRampRPM = 0;
          PWM_width_us = 1000;
          Send_PWM_Signal(false);
          currentState = SETUP_SCREEN;
          currentMenuSelection = SELECT_TARGET_RPM_STAGE1;
          Serial.println("Deceleration complete. Motor stopped. Returning to SETUP_SCREEN.");
          display.clearDisplay(); // Full clear upon returning to setup
          display.display();      // Push the clear immediately
        }
      }
      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM();
        updatePWM_PID(currentRampRPM);
      }
      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;

    case ABORTDECEL:
      PWM_width_us = 1000; // Immediate cut of PWM signal
      Send_PWM_Signal(false);

      if (now - previousMotorTime >= motorInterval) {
        previousMotorTime = now;
        updateRPM(); // Get the actual current RPM
      }

      // Transition to SETUP_SCREEN once the actual RPM is near zero
      if (abortStartTime == 0) {
        abortStartTime = now;
      }
      if (currentRPM < RPM_TOLERANCE || (now - abortStartTime >= ABORT_TIMEOUT_MS)) {
          motorJustStarted = true; 
          currentRPM = 0;
          accelerationStartTime = 0;
          currentState = SETUP_SCREEN;
          currentMenuSelection = SELECT_TARGET_RPM_STAGE1;
          Serial.println("ABORTDECEL: Motor stopped immediately. Returning to SETUP_SCREEN.");
          display.clearDisplay();
          display.display();
      }

      if (now - previousDisplayTime > displayInterval_spinStates) {
        previousDisplayTime = now;
        updateDisplayInSpinStates();
      }
      break;
  }
}

void checkButtons() {
  unsigned long now = millis();

  // Button 1: Adjust value UP
  if (digitalRead(BUTTON1) == HIGH && now - lastPress1 > debounceTime) {
    lastPress1 = now;
    if (currentState == SETUP_SCREEN) {
      switch (currentMenuSelection) {
        case SELECT_TARGET_RPM_STAGE1:
          targetRPM_Stage1 += 500;
          if (targetRPM_Stage1 > 10000) targetRPM_Stage1 = 10000;
          Serial.print("Target RPM S1: "); Serial.println((int)targetRPM_Stage1);
          break;
        case SELECT_HOLD_DURATION_STAGE1:
          HOLD_DURATION_MS_STAGE1 += 1000;
          if (HOLD_DURATION_MS_STAGE1 > 60000) HOLD_DURATION_MS_STAGE1 = 60000;
          Serial.print("Hold Duration S1: "); Serial.print(HOLD_DURATION_MS_STAGE1 / 1000); Serial.println("s");
          break;
        case SELECT_ACCELERATION_RATE_STAGE1:
          RAMP_STEP_RPM_PER_SEC_STAGE1 += 100;
          if (RAMP_STEP_RPM_PER_SEC_STAGE1 > 4000) RAMP_STEP_RPM_PER_SEC_STAGE1 = 4000;
          Serial.print("Accel Rate S1: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_STAGE1); Serial.println(" RPM/s");
          break;
        case SELECT_TARGET_RPM_STAGE2:
          targetRPM_Stage2 += 500;
          if (targetRPM_Stage2 > 10000) targetRPM_Stage2 = 10000;
          Serial.print("Target RPM S2: "); Serial.println((int)targetRPM_Stage2);
          break;
        case SELECT_HOLD_DURATION_STAGE2:
          HOLD_DURATION_MS_STAGE2 += 1000;
          if (HOLD_DURATION_MS_STAGE2 > 60000) HOLD_DURATION_MS_STAGE2 = 60000;
          Serial.print("Hold Duration S2: "); Serial.print(HOLD_DURATION_MS_STAGE2 / 1000); Serial.println("s");
          break;
        case SELECT_ACCELERATION_RATE_STAGE2:
          RAMP_STEP_RPM_PER_SEC_STAGE2 += 100;
          if (RAMP_STEP_RPM_PER_SEC_STAGE2 > 4000) RAMP_STEP_RPM_PER_SEC_STAGE2 = 4000;
          Serial.print("Accel Rate S2: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_STAGE2); Serial.println(" RPM/s");
          break;
        case SELECT_DECELERATION_RATE: 
          RAMP_STEP_RPM_PER_SEC_DECEL += 100;
          if (RAMP_STEP_RPM_PER_SEC_DECEL > 4000) RAMP_STEP_RPM_PER_SEC_DECEL = 4000; // Max limit
          Serial.print("Decel Rate: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_DECEL); Serial.println(" RPM/s");
          break;
      }
      previousDisplayTime = 0; // Force an immediate redraw
    }
  }

  // Button 2: Adjust value DOWN
  if (digitalRead(BUTTON2) == HIGH && now - lastPress2 > debounceTime) {
    lastPress2 = now;
    if (currentState == SETUP_SCREEN) {
      switch (currentMenuSelection) {
        case SELECT_TARGET_RPM_STAGE1:
          targetRPM_Stage1 -= 500;
          if (targetRPM_Stage1 < 0) targetRPM_Stage1 = 0;
          Serial.print("Target RPM S1: "); Serial.println((int)targetRPM_Stage1);
          break;
        case SELECT_HOLD_DURATION_STAGE1:
          if (HOLD_DURATION_MS_STAGE1 >= 1000) HOLD_DURATION_MS_STAGE1 -= 1000;
          else HOLD_DURATION_MS_STAGE1 = 0;
          Serial.print("Hold Duration S1: "); Serial.print(HOLD_DURATION_MS_STAGE1 / 1000); Serial.println("s");
          break;
        case SELECT_ACCELERATION_RATE_STAGE1:
          if (RAMP_STEP_RPM_PER_SEC_STAGE1 >= 300) RAMP_STEP_RPM_PER_SEC_STAGE1 -= 100;
          else RAMP_STEP_RPM_PER_SEC_STAGE1 = 100;
          Serial.print("Accel Rate S1: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_STAGE1); Serial.println(" RPM/s");
          break;
        case SELECT_TARGET_RPM_STAGE2:
          targetRPM_Stage2 -= 500;
          if (targetRPM_Stage2 < 0) targetRPM_Stage2 = 0;
          Serial.print("Target RPM S2: "); Serial.println((int)targetRPM_Stage2);
          break;
        case SELECT_HOLD_DURATION_STAGE2:
          if (HOLD_DURATION_MS_STAGE2 >= 1000) HOLD_DURATION_MS_STAGE2 -= 1000;
          else HOLD_DURATION_MS_STAGE2 = 0;
          Serial.print("Hold Duration S2: "); Serial.print(HOLD_DURATION_MS_STAGE2 / 1000); Serial.println("s");
          break;
        case SELECT_ACCELERATION_RATE_STAGE2:
          if (RAMP_STEP_RPM_PER_SEC_STAGE2 >= 300) RAMP_STEP_RPM_PER_SEC_STAGE2 -= 100;
          else RAMP_STEP_RPM_PER_SEC_STAGE2 = 100;
          Serial.print("Accel Rate S2: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_STAGE2); Serial.println(" RPM/s");
          break;
        case SELECT_DECELERATION_RATE: // <--- NEW: Adjust Deceleration Rate DOWN
          if (RAMP_STEP_RPM_PER_SEC_DECEL >= 100) RAMP_STEP_RPM_PER_SEC_DECEL -= 100;
          else RAMP_STEP_RPM_PER_SEC_DECEL = 100; // Min limit
          Serial.print("Decel Rate: "); Serial.print((int)RAMP_STEP_RPM_PER_SEC_DECEL); Serial.println(" RPM/s");
          break;
      }
      previousDisplayTime = 0; // Force an immediate redraw
    }
  }

  // Button 3: Select next parameter / Start process
  if (digitalRead(BUTTON3) == HIGH && now - lastPress3 > debounceTime) {
    lastPress3 = now;

    if (currentState == SETUP_SCREEN) {
      // UPDATED: Check for the new last menu item (SELECT_DECELERATION_RATE)
      if (currentMenuSelection == SELECT_DECELERATION_RATE) {
          currentState = PRE_SPIN_DELAY;
          integral = 0;
          previous_error = 0;
          delayStartTime = 0;
          currentRPM = 0;
          Serial.println("BUTTON3 pressed: Last menu item confirmed. Entering pre-spin delay.");
      } else {
          currentMenuSelection = (SetupMenuSelection)((currentMenuSelection + 1));
          if (currentMenuSelection >= NUM_MENU_ITEMS) {
            currentMenuSelection = SELECT_TARGET_RPM_STAGE1; // Loop back to the first item
          }
          Serial.print("Menu Selection: ");
          switch(currentMenuSelection) {
            case SELECT_TARGET_RPM_STAGE1: Serial.println("Target RPM S1"); break;
            case SELECT_HOLD_DURATION_STAGE1: Serial.println("Hold Duration S1"); break;
            case SELECT_ACCELERATION_RATE_STAGE1: Serial.println("Accel Rate S1"); break;
            case SELECT_TARGET_RPM_STAGE2: Serial.println("Target RPM S2"); break;
            case SELECT_HOLD_DURATION_STAGE2: Serial.println("Hold Duration S2"); break;
            case SELECT_ACCELERATION_RATE_STAGE2: Serial.println("Accel Rate S2"); break;
            case SELECT_DECELERATION_RATE: Serial.println("Deceleration Rate"); break; // <--- NEW: Add for serial debug
            default: Serial.println("Unknown"); break;
          }
      }
      previousDisplayTime = 0; // Force an immediate redraw
    }
    else if (currentState == PRE_SPIN_DELAY) {
      currentState = SETUP_SCREEN;
      currentMenuSelection = SELECT_TARGET_RPM_STAGE1;
      delayStartTime = 0;
      motorJustStarted = true; 
      PWM_width_us = 1000;
      Send_PWM_Signal(false);
      Serial.println("BUTTON3 pressed: Aborted pre-spin delay. Returning to SETUP_SCREEN.");
      display.clearDisplay(); // Clear on state transition
      display.display();      // Push the clear immediately
    }
    else if (currentState == ACCELERATING_STAGE1 || currentState == HOLDING_STAGE1 ||
             currentState == ACCELERATING_STAGE2 || currentState == HOLDING_STAGE2 ||
             currentState == DECELERATING) {
      abortStartTime = 0;
      currentState = ABORTDECEL;
      lastRampUpdateTime = now;
      currentRampRPM = currentRPM;
      Serial.println("BUTTON3 pressed: Stopping motor. Entering ABORTDECEL state.");
      display.clearDisplay(); // Clear on state transition
      display.display();      // Push the clear immediately
    }
  }
}

void updateRPM() {
  unsigned long localT;
  noInterrupts();
  localT = T;
  interrupts();

  float calculatedRPM;

  // --- Initial Zero Enforcement and Stale Data Handling ---
  // If no pulses registered since reset OR it's been too long since any pulse (motor is stopped)
  // The magic number (60000000 / (ENCODER_N * RPM_TOLERANCE)) represents the T value for RPM_TOLERANCE
  // If localT is greater than this, it means RPM is below RPM_TOLERANCE
  // If you are worried about stale T, you could check 'now - lastEncoderMicros' directly in the ISR or
  // reset 'T' within ISR after a long timeout if no pulses
  if (localT == 0 || localT > (60000000.0 / (ENCODER_N * RPM_TOLERANCE))) {
      currentRPM = 0;
      motorJustStarted = true; // Reset flag if we've gone to zero
      return;
  }

  // Calculate RPM
  calculatedRPM = 60000000.0 / (localT * ENCODER_N) * 0.75; // Your existing calculation

  // --- Smoothing/Filtering ---
  // This helps prevent single noisy readings from causing huge currentRPM spikes
  // (Keep RPM_FILTER_ALPHA as a global const float, e.g., 0.2 to 0.5)
  // Example: const float RPM_FILTER_ALPHA = 0.3;
  static float filteredRPM = 0; // Static to retain value across calls
  if (motorJustStarted) { // When motor just started, initialize filter with first valid reading
      filteredRPM = calculatedRPM;
      motorJustStarted = false;
  } else {
      filteredRPM = (RPM_FILTER_ALPHA * calculatedRPM) + ((1.0 - RPM_FILTER_ALPHA) * filteredRPM);
  }

  // Apply a final threshold for very low speeds after filtering
  if (filteredRPM < RPM_TOLERANCE) {
      currentRPM = 0;
  } else {
      currentRPM = filteredRPM;
  }
}

void updatePWM_PID(float effectiveTargetRPM) {
  float error = effectiveTargetRPM - currentRPM;
  integral += error;
  float derivative = error - previous_error;
  float output = Kp * error + Ki * integral + Kd * derivative;
  previous_error = error;

  PWM_width_us += output;
  PWM_width_us = constrain(PWM_width_us, 1000, 2000);

  Send_PWM_Signal(false);
}

void Send_PWM_Signal(bool print) {
  DutyCycle = map(PWM_width_us, 1000, 2000, 3275, 6553);
  ledcWrite(PWM_PIN, DutyCycle);

  if (print) {
    Serial.print("PWM width: ");
    Serial.print(PWM_width_us);
    Serial.print(" us | DutyCycle: ");
    Serial.print(DutyCycle);
    Serial.print(" Speed: ");
    Serial.print(map(PWM_width_us, 1000, 2000, 0, 100));
    Serial.println("%");
  }
}

// Dedicated function for active spinning states display
void updateDisplayInSpinStates() {
  display.clearDisplay(); // Always clear the full screen for dynamic states
  display.setFont(&FreeMonoBold9pt7b);
  display.setTextColor(WHITE, BLACK); // Ensure text is white with a black background

  // Line 1: Current Actual RPM (always show actual measured RPM here)
  display.setCursor(0, 12);
  display.print("RPM: ");
  display.println((int)currentRPM); // This is the actual measured RPM

  // Line 2: State / Status and **Current Ramp Target** for current stage
  display.setCursor(0, 28);
  switch (currentState) {
    case PRE_SPIN_DELAY:
      display.print("DELAY: ");
      display.print((preSpinDelayDuration - (millis() - delayStartTime)) / 1000);
      display.print("s");
      break;
    case ACCELERATING_STAGE1:
      display.print("RAMP S1");
      display.setCursor(80, 28); 
      display.print((int)currentRampRPM);
      break;
    case HOLDING_STAGE1:
      display.print("HOLD S1:");
      display.setCursor(90, 28);
      if (holdingTimerActive) {
          unsigned long remainingTime = HOLD_DURATION_MS_STAGE1 - (millis() - holdStartTime);
          if (remainingTime > HOLD_DURATION_MS_STAGE1) remainingTime = 0;
          display.print(remainingTime / 1000);
          display.print("s");
      } else {
          display.print("Paused)");
      }
      break;
    case ACCELERATING_STAGE2:
      display.print("RAMP S2");
      display.setCursor(80, 28); 
      display.print((int)currentRampRPM);
      break;
    case HOLDING_STAGE2:
      display.print("HOLD S2:");
      display.setCursor(90, 28);
      if (holdingTimerActive) {
          unsigned long remainingTime = HOLD_DURATION_MS_STAGE2 - (millis() - holdStartTime);
          if (remainingTime > HOLD_DURATION_MS_STAGE2) remainingTime = 0;
          display.print(remainingTime / 1000);
          display.print("s");
      } else {
          display.print("Paused)");
      }
      break;
    case DECELERATING:
      display.print("DECEL:");
      display.setCursor(80, 28); // Consistent position for RPM value
      display.print((int)currentRampRPM);
      break;
    case ABORTDECEL:
      display.print("ABORT:");
      display.setCursor(80, 28); // Consistent position for RPM value
      display.print((int)currentRampRPM);
      break;
  }

  // Line 3: PWM value 
  display.setTextSize(1);
  display.setCursor(0, 43);
  display.print("PWM: ");
  display.print(PWM_width_us);

  // Line 4: Final Target RPM (the ultimate goal RPM for the *current* stage)
  display.setTextSize(1);
  display.setCursor(0, 57);
  display.print("Target:");
  if (currentState == ACCELERATING_STAGE1 || currentState == HOLDING_STAGE1) {
    display.print((int)targetRPM_Stage1);
  } else if (currentState == ACCELERATING_STAGE2 || currentState == HOLDING_STAGE2) {
    display.print((int)targetRPM_Stage2);
  } else if (currentState == DECELERATING || currentState == ABORTDECEL || currentState == PRE_SPIN_DELAY) {
    display.print("0"); // Target is ultimately 0 when decelerating or in pre-spin
  }
  display.display();
}