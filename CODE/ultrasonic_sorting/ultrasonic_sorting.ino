/*
   Full Project Combined Code (Annotated Version)

   Language: Arduino (C++)
   Target:   ESP32
   Author:   Seth Evans
   Date:     2025 01 19

   Run mode 0: Robot stopped
   Run mode 1-2: Home Position Calibration
   Run mode 3: Green pebble calibration
   Run mode 4: Autonomous Mode

   This project controls an ESP32-based robot using:
    - Motor control (with PWM and encoders)
    - Ultrasonic sensor for distance measurements
    - TCS34725 color sensor for color detection
    - Adafruit NeoPixel for LED status indication
    - Button input (with debounce via interrupts)

   Debugging macros are available (commented out by default).
*/

// Uncomment keywords to enable debugging output
// #define DEBUG_DRIVE_SPEED    1
// #define DEBUG_ENCODER_COUNTS  1

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <SPI.h>
#include "Adafruit_TCS34725.h"

// Global variables for ultrasonic sensor averaging
uint32_t count = 0;
uint32_t runningTotal = 0;
uint32_t currentAverage;
bool enterFlag = false;
bool exitFlag = false;

// Forward declarations for helper functions
void doHeartbeat();
void setMotor(int dir, int pwm, int in1, int in2);
void ARDUINO_ISR_ATTR buttonISR(void* arg);
void ARDUINO_ISR_ATTR encoderISR(void* arg);
void initUltrasonic(struct Ultrasonic* us);
void ping(struct Ultrasonic* us);
uint32_t getEchoTime(struct Ultrasonic* us);
uint32_t usToCm(uint32_t us);
uint32_t usToIn(uint32_t us);
void ARDUINO_ISR_ATTR usTimerISR(void* arg);
void ARDUINO_ISR_ATTR echoISR(void* arg);

// Data structure definitions for hardware components

// Button structure: stores pin, debounce info, and press state.
struct Button {
  const int pin;
  volatile uint32_t numberPresses;
  uint32_t nextPressTime;
  volatile bool pressed;
};

// Encoder structure: holds encoder pin assignments and position.
struct Encoder {
  const int PinA;
  const int PinB;
  volatile long pos;
};

// Ultrasonic sensor structure: stores pin assignments and timing info.
struct Ultrasonic {
  const int triggerPin;
  const int echoPin;
  volatile uint32_t pulseBegin = 0;
  volatile uint32_t pulseEnd = 0;
  volatile bool newEcho = false;
  volatile bool timeout = false;
  hw_timer_t* pTimer = NULL;
};

// Constants for timing, motor control, sensor pins, etc.
const int cHeartbeatInterval = 75;
const int cSmartLED = 23;
const int cSmartLEDCount = 1;
const long cDebounceDelay = 170;
const int cNumMotors = 2;
const int cIN1Pin[] = { 26, 16 };
const int cIN2Pin[] = { 27, 17 };
const int cPWMRes = 8;
const int cMinPWM = 150;
const int cMaxPWM = pow(2, cPWMRes) - 1;
const int cPWMFreq = 20000;
const int cCountsRev = 1096;
const int cPotPin = 36;
const int cMotorEnablePin = 39;
const int cTrigger = 11;
const int cMaxEcho = 15000;
const int cSDA = 18;     // I2C data pin for TCS34725
const int cSCL = 19;     // I2C clock pin for TCS34725
const int cTCSLED = 14;  // LED control for TCS34725 sensor
const int cLEDSwitch = 34;

// Variables for color sensor calibration and robot operation modes.
int redRange[] = { 300, 0 };
int greenRange[] = { 300, 0 };
int blueRange[] = { 300, 0 };
int highBlue = 0;
int lowGreen = 300;
bool marbleLoaded;
int startTime;
int marbleLoadCount;
int averageIndex;
int averageCount;
bool reached = false;
int runningTotalRed;
int runningTotalGreen;
int runningTotalBlue;
int runningTotalClarity;
int averageRed[3];
int averageGreen[3];
int averageBlue[3];
int averageClarity;
unsigned long currentTime;
long deltaPos;
long deltaPos2;
int nowTime = 0;
boolean motorsEnabled = true;
boolean timeUp3sec = false;
boolean timeUp2sec = false;
uint32_t lastHeartbeat = 0;
uint32_t curMillis = 0;
uint32_t timerCount3sec = 0;
uint32_t echoTime;
uint32_t timerCount2sec = 0;
uint32_t robotModeIndex = 0;
uint32_t lastTime = 0;
Button modeButton = { 0, 0, 0, false };
Encoder encoder[] = { { 25, 33, 0 }, { 32, 35, 0 } };
uint8_t driveSpeed;
uint8_t driveIndex;
Ultrasonic ultrasonic = { 21, 22 };
uint32_t lastPulse = 0;
uint32_t cycles = 0;
uint32_t cycles2 = 0;
uint32_t lastPrintTime = 0;
uint8_t ultraIndex = 0;
long initialPos2 = 0;
long initialPos = 0;
bool newDistanceReady = false;
bool isGreen = false;
uint8_t sorterIndex = 0;
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_2_4MS, TCS34725_GAIN_4X);
bool tcsFlag = 0;
uint32_t count2 = 0;
unsigned long lastUpdate = 0;
unsigned long interval = 100;  // Interval for ultrasonic ping (milliseconds)
int baseColour[3];
Adafruit_NeoPixel SmartLEDs(cSmartLEDCount, cSmartLED, NEO_RGB + NEO_KHZ800);
uint16_t r, g, b, c;  // Variables for raw color sensor readings

// LED brightness levels and mode indicator colors for status feedback.
unsigned char LEDBrightnessIndex = 0;
unsigned char LEDBrightnessLevels[] = { 0, 0, 0, 5, 15, 30, 45, 60, 75, 90, 105, 120, 135, 150, 135, 120, 105, 90, 75, 60, 45, 30, 15, 5, 0 };

uint32_t modeIndicator[6] = {
  SmartLEDs.Color(255, 0, 0),
  SmartLEDs.Color(0, 255, 0),
  SmartLEDs.Color(0, 0, 255),
  SmartLEDs.Color(255, 255, 0),
  SmartLEDs.Color(0, 255, 255),
  SmartLEDs.Color(255, 0, 255)
};

/*
  setup()

  - Initializes serial communication, LED indicator, and I2C for the color sensor.
  - Configures motor control pins and attaches PWM channels.
  - Sets up interrupts for the encoder and mode button.
  - Initializes the ultrasonic sensor.
*/
void setup() {
  Serial.begin(115200);
  SmartLEDs.begin();
  SmartLEDs.clear();
  SmartLEDs.setPixelColor(0, SmartLEDs.Color(0, 0, 0));
  SmartLEDs.setBrightness(0);
  SmartLEDs.show();

  Wire.setPins(cSDA, cSCL);           // Set I2C pins for the TCS34725 sensor
  pinMode(cTCSLED, OUTPUT);           // Control LED on TCS34725
  pinMode(cLEDSwitch, INPUT_PULLUP);  // Read switch state for TCS34725 LED

  // Initialize the TCS34725 color sensor and set flag accordingly
  if (tcs.begin()) {
    Serial.printf("Found TCS34725 colour sensor\n");
    tcsFlag = true;
  } else {
    Serial.printf("No TCS34725 found ... check your connections\n");
    tcsFlag = false;
  }
  // Setup PWM channels and encoder interrupts for each motor.
  for (int k = 0; k < cNumMotors; k++) {
    ledcAttach(cIN1Pin[k], cPWMFreq, cPWMRes);
    ledcAttach(cIN2Pin[k], cPWMFreq, cPWMRes);
    pinMode(encoder[k].PinA, INPUT);
    pinMode(encoder[k].PinB, INPUT);
    attachInterruptArg(encoder[k].PinA, encoderISR, &encoder[k], RISING);
  }

  // Setup the mode button with a debounce interrupt.
  pinMode(modeButton.pin, INPUT_PULLUP);
  attachInterruptArg(modeButton.pin, buttonISR, &modeButton, FALLING);
  pinMode(cPotPin, INPUT);
  pinMode(cMotorEnablePin, INPUT);
  initUltrasonic(&ultrasonic);
}

/*
  loop()

  - Main control loop for the robot.
  - Reads encoder values and updates timer counters.
  - Manages robot operation modes (stopped, calibration, autonomous, etc.) using a switch-case.
  - Handles color sensor readings, motor control, and ultrasonic distance measurements.
  - Updates the heartbeat LED indicator.
*/
void loop() {
  long pos[] = { 0, 0 };
  int pot = 0;
  uint32_t pulseDuration;

  // Safely read encoder positions (critical section)
  noInterrupts();
  for (int k = 0; k < cNumMotors; k++) {
    pos[k] = encoder[k].pos;
  }
  interrupts();

  uint32_t curTime = micros();
  if (curTime - lastTime > 1000) {
    lastTime = curTime;

    // Update timing counters for mode transitions
    timerCount3sec += 1;
    if (timerCount3sec > 3000) {
      timerCount3sec = 0;
      timeUp3sec = true;
    }

    timerCount2sec += 1;
    if (timerCount2sec > 2000) {
      timerCount2sec = 0;
      timeUp2sec = true;
    }

    // Change robot mode when the button is pressed
    if (modeButton.pressed) {
      robotModeIndex++;
      robotModeIndex = robotModeIndex & 7;
      timerCount3sec = 0;
      timeUp3sec = false;
      modeButton.pressed = false;
    }

    // Check hardware motor enable status
    motorsEnabled = !digitalRead(cMotorEnablePin);

    // Execute behavior based on the current robot mode
    switch (robotModeIndex) {
      case 0:
        // Mode 0: Robot is stopped. Reset motor outputs and encoder counts.
        setMotor(0, 0, cIN1Pin[0], cIN2Pin[0]);
        setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
        encoder[0].pos = 0;
        encoder[1].pos = 0;
        driveIndex = 0;
        timerCount2sec = 0;
        timeUp2sec = false;
        break;

      case 1:
        // Mode 1: Calibration for sorter and lifting.
        driveSpeed = 175;
        setMotor(-1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
        driveSpeed = 255;
        setMotor(-1, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
        break;

      case 2:
        // Mode 2: Calibration continued with different motor directions.
        driveSpeed = 175;
        setMotor(1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
        driveSpeed = 255;
        setMotor(-1, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
        initialPos2 = encoder[1].pos;
        break;
        
      case 3:
        // Mode 3: Green Marble Calibration using the TCS34725 sensor.
        digitalWrite(cTCSLED, !digitalRead(cLEDSwitch));  // Control onboard LED based on switch state
        if (tcsFlag) {
          tcs.getRawData(&r, &g, &b, &c);  // Retrieve raw RGBC values
        }
#ifdef PRINT_COLOUR
        // Debug: Print color sensor data if enabled.
#endif
        // Calibration logic based on encoder position and sensor averaging.
        switch (averageIndex) {
          case 0:
            driveSpeed = 200;
            deltaPos2 = encoder[1].pos - initialPos2;
            if (deltaPos2 < 250) {
              setMotor(1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
            } else {
              setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
            }
            Serial.printf("%ld\n", count2);

            if (averageCount == 3) {
              averageIndex = 2;
            }
            if (count2 > 1000) {
              if (g < greenRange[0]) {
                greenRange[0] = g;
              }
              if (g > greenRange[1]) {
                greenRange[1] = g;
              }
              if (r < redRange[0]) {
                redRange[0] = r;
              }
              if (r > redRange[1]) {
                redRange[1] = r;
              }
              if (b < blueRange[0]) {
                blueRange[0] = b;
              }
              if (b > blueRange[1]) {
                blueRange[1] = b;
              }
            }
            if (count2 == 1500 && averageCount != 3) {
              averageIndex = 1;
              averageCount++;
              count2 = 0;
            }
            count2++;
            break;
          case 1:
            driveSpeed = 200;
            deltaPos2 = encoder[1].pos - initialPos2;
            if (deltaPos2 > -100) {
              setMotor(-1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
            } else {
              setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
              averageIndex = 0;
            }
            break;
          case 2:
            count2++;
            if (count2 == 3) {
              Serial.printf("Green Marble Average RGB:\n");
              // Adjust calibration ranges with a small margin.
              redRange[0] -= 5;
              redRange[1] += 5;
              greenRange[0] -= 5;
              greenRange[1] += 5;
              blueRange[0] -= 5;
              blueRange[1] += 5;
              Serial.printf("Red Range %ld-%ld\n", redRange[0], redRange[1]);
              Serial.printf("Green Range %ld-%ld\n", greenRange[0], greenRange[1]);
              Serial.printf("Blue Range %ld-%ld\n", blueRange[0], blueRange[1]);
              robotModeIndex++;
            }
            break;
        }
        break;
      case 4:
        // Mode 4: Autonomous mode. Combine color detection and ultrasonic sensor for navigation.
        currentTime = millis();
        // Read and process color sensor data.
        digitalWrite(cTCSLED, !digitalRead(cLEDSwitch));
        if (tcsFlag) {
          tcs.getRawData(&r, &g, &b, &c);
        }
#ifdef PRINT_COLOUR
        // Debug: Optionally print color data.
#endif
        driveSpeed = 200;
        deltaPos2 = encoder[1].pos - initialPos2;
        // Sorting mechanism based on green color detection.
        switch (sorterIndex) {
          case 0:
            if (!reached) {
              setMotor(1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
            }
            if (deltaPos2 >= 500) {
              reached = true;
            }
            if (deltaPos2 > 0 && reached) {
              setMotor(-1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
              if (deltaPos2 == 200) {
                setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
                cycles2++;
              }
            } else if (deltaPos2 <= 0) {
              reached = false;
            }

            // Check if sensor readings match the calibrated green color.
            if ((g < greenRange[1]) && (g > greenRange[0])) {
              if ((r < redRange[1]) && (r > redRange[0])) {
                if ((b < blueRange[1]) && (b > blueRange[0])) {
                  sorterIndex = 1;
                  Serial.printf("IS GREEN");
                  Serial.printf("R: %d, G: %d, B: %d, C %d\n", r, g, b, c);
                }
              }
            }
            if (cycles2 == 100) {
              Serial.printf("IS NOT GREEN");
              Serial.printf("R: %d, G: %d, B: %d, C %d\n", r, g, b, c);
              cycles2 = 0;
            }
            cycles2++;
            break;
          case 1:
            // Continue motion if green object is confirmed.
            if (deltaPos2 < 850) {
              setMotor(1, driveSpeed, cIN1Pin[1], cIN2Pin[1]);
            } else {
              sorterIndex = 0;
            }
            break;
        }
        // Ultrasonic sensor section for obstacle detection and navigation.
        switch (ultraIndex) {
          case 0:
            // Periodically send an ultrasonic ping.
            if (currentTime - lastUpdate >= interval && lastPulse > 0) {
              lastUpdate = currentTime;
              ping(&ultrasonic);
            }
            echoTime = getEchoTime(&ultrasonic);
            if (echoTime > 0) {
              pulseDuration = echoTime;
              lastPulse = pulseDuration;
              newDistanceReady = true;
            }

            if (newDistanceReady) {
              runningTotal += usToCm(lastPulse);
              Serial.printf("Ultrasound: %ld us = %ld cm = %ld in\n", lastPulse, usToCm(lastPulse), usToIn(lastPulse));
              count++;
              if (count == 10) {
                currentAverage = runningTotal / count;
                if (currentAverage < 10 && !enterFlag) {
                  enterFlag = true;
                } else if (currentAverage > 10 && enterFlag) {
                  initialPos = encoder[0].pos;
                  ultraIndex = 1;
                  enterFlag = false;
                }
                count = 0;
                runningTotal = 0;
              }  
              newDistanceReady = false;
            }
            break;
          case 1:
            driveSpeed = 255;
            if (encoder[0].pos < (350 + initialPos)) {
              Serial.printf("Encoder3 Pos: %ld\nDelta Pos: %ld\n", encoder[0].pos, deltaPos);
              setMotor(1, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
            } else {
              Serial.println("Im here");
              for (int h = 0; h < 8; h++) {
                setMotor(0, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
              }
              ultraIndex++;
              nowTime = millis();
            }
            break;
          case 2:
            if (millis() > (nowTime + 2000)) {
              if ((encoder[0].pos > initialPos)) {
                Serial.printf("Encoder Pos: %ld\nDelta Pos: %ld\n", encoder[0].pos, deltaPos);
                setMotor(-1, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
              } else {
                cycles = 0;
                setMotor(0, driveSpeed, cIN1Pin[0], cIN2Pin[0]);
                ultraIndex = 0;
              }
            }
            break;
        }
        break;
      case 5:
      case 6:
      case 7:
        // If mode exceeds defined modes, reset to mode 0.
        robotModeIndex = 0;
        break;
    }
  }
  // Update the LED heartbeat indicator.
  doHeartbeat();
  // End of main loop.
}

/*
  Helper Functions Section

  These functions handle:
    - Ultrasonic sensor initialization and reading.
    - Motor control via PWM.
    - LED heartbeat updates.
    - Interrupt service routines for button and encoder.
*/

// Initialize the ultrasonic sensor hardware and timer.
void initUltrasonic(Ultrasonic* us) {
  pinMode(us->triggerPin, OUTPUT);                       // Set trigger pin as output
  pinMode(us->echoPin, INPUT);                           // Set echo pin as input
  attachInterruptArg(us->echoPin, echoISR, us, CHANGE);  // Attach ISR to echo pin changes
  us->pTimer = timerBegin(1000000);                      // Start a timer with 1 MHz frequency
  timerAttachInterruptArg(us->pTimer, usTimerISR, us);   // Attach timer ISR for ultrasonic control
}

// Returns true if an ultrasonic reading is complete or has timed out.
bool ultrasonicCycleDone(Ultrasonic* us) {
  return us->newEcho || us->timeout;
}

// Get the last measured distance (in cm) from the ultrasonic sensor.
uint32_t ultrasonicGetDistance(Ultrasonic* us) {
  uint32_t echo = getEchoTime(us);
  return echo > 0 ? usToCm(echo) : 0;
}

// Start an ultrasonic ping by sending a pulse from the trigger pin.
void ping(Ultrasonic* us) {
  timerRestart(us->pTimer);                    // Restart timer at 0
  timerAlarm(us->pTimer, cTrigger, false, 0);  // Set one-shot timer for trigger duration
  digitalWrite(us->triggerPin, HIGH);          // Send pulse
  us->timeout = false;                         // Reset timeout flag
}

// Heartbeat function to update LED brightness and color based on robot mode.
void doHeartbeat() {
  curMillis = millis();
  if ((curMillis - lastHeartbeat) > cHeartbeatInterval) {
    lastHeartbeat = curMillis;
    LEDBrightnessIndex++;
    if (LEDBrightnessIndex >= sizeof(LEDBrightnessLevels)) {
      LEDBrightnessIndex = 0;
    }
    SmartLEDs.setBrightness(LEDBrightnessLevels[LEDBrightnessIndex]);
    SmartLEDs.setPixelColor(0, modeIndicator[robotModeIndex]);
    SmartLEDs.show();
  }
}

// Set motor speed and direction using PWM channels.
void setMotor(int dir, int pwm, int in1, int in2) {
  if (dir == 1) {
    ledcWrite(in1, pwm);
    ledcWrite(in2, 0);
  } else if (dir == -1) {
    ledcWrite(in1, 0);
    ledcWrite(in2, pwm);
  } else {
    ledcWrite(in1, 0);
    ledcWrite(in2, 0);
  }
}

// Interrupt Service Routine (ISR) for button press with debounce.
void ARDUINO_ISR_ATTR buttonISR(void* arg) {
  Button* s = static_cast<Button*>(arg);
  uint32_t pressTime = millis();
  if (pressTime > s->nextPressTime) {
    s->numberPresses += 1;
    s->pressed = true;
    s->nextPressTime = pressTime + cDebounceDelay;
  }
}

// ISR for encoder changes to update position count.
void ARDUINO_ISR_ATTR encoderISR(void* arg) {
  Encoder* s = static_cast<Encoder*>(arg);
  int b = digitalRead(s->PinB);
  if (b > 0) {
    s->pos++;
  } else {
    s->pos--;
  }
}

// Timer ISR for ultrasonic sensor: manages trigger pulse and echo timeout.
void ARDUINO_ISR_ATTR usTimerISR(void* arg) {
  Ultrasonic* us = static_cast<Ultrasonic*>(arg);
  if (timerRead(us->pTimer) < cTrigger + 10) {
    digitalWrite(us->triggerPin, LOW);
    timerRestart(us->pTimer);
    timerAlarm(us->pTimer, cMaxEcho, false, 0);
  } else {
    us->timeout = true;
  }
}

// ISR for echo pin state changes to record pulse start and end times.
void ARDUINO_ISR_ATTR echoISR(void* arg) {
  Ultrasonic* us = static_cast<Ultrasonic*>(arg);
  if (digitalRead(us->echoPin)) {
    us->pulseBegin = micros();
  } else if (!us->timeout) {
    us->pulseEnd = micros();
    us->newEcho = true;
  }
}

// Retrieve the echo time from the ultrasonic sensor reading.
uint32_t getEchoTime(Ultrasonic* us) {
  if (ultrasonic.newEcho && !ultrasonic.timeout) {
    ultrasonic.newEcho = false;
    return ultrasonic.pulseEnd - ultrasonic.pulseBegin;
  } else {
    return 0;
  }
}

// Convert microseconds to centimeters.
uint32_t usToCm(uint32_t us) {
  return (uint32_t)((double)us * 0.01724);
}

// Convert microseconds to inches.
uint32_t usToIn(uint32_t us) {
  return (uint32_t)((double)us * 0.006757);
}
