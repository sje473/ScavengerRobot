/*
   ESP32 Robot Control with Servo, Motors, and Smart LED
   ------------------------------------------------------
   This sketch demonstrates an ESP32-based robot control system that:
     - Uses an ESP32Servo to control a servo motor
     - Drives two DC motors via PWM signals with encoder feedback
     - Implements a heartbeat Smart LED using an Adafruit NeoPixel
     - Reads a pushbutton (with debounce) and encoder signals using interrupts

   Key components:
     • Servo: Controlled via ESP32Servo, attached to a designated GPIO pin
     • Motors: Two motors with forward and reverse capabilities using PWM channels
     • Encoders: Two encoders (one per motor) to track position
     • Smart LED: Provides visual feedback (heartbeat effect) via color and brightness
     • Button: Uses interrupts for debounced pushbutton input to change operation modes
*/

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <ESP32Servo.h>

// Create a Servo object
Servo myServo;

// Define the servo signal pin and pulse width limits (in microseconds)
const int servoPin = 4;  // Servo signal connected to GPIO 4
int minUs = 500;   // Minimum pulse width (0° position)
int maxUs = 2400;  // Maximum pulse width (180° position)

// Global variables for robot operation and encoder thresholds
int robotEncodeRange = 3000;  // Target encoder count for motion
int encodeInc = 1000;         // Increment value to adjust robotEncodeRange

// Function declarations (forward declarations)
void doHeartbeat();
void setMotor(int dir, int pwm, int in1, int in2);
void ARDUINO_ISR_ATTR buttonISR(void* arg);
void ARDUINO_ISR_ATTR encoderISR(void* arg);

// ----------------------
// Hardware Structures
// ----------------------

// Button structure for pushbutton handling with debounce
struct Button {
  const int pin;                    // GPIO pin for the button
  volatile uint32_t numberPresses;  // Counter for number of button presses
  uint32_t nextPressTime;           // Time (ms) after which next press is valid (debounce)
  volatile bool pressed;            // Flag indicating a button press event
};

// Encoder structure to store encoder pin assignments and current position
struct Encoder {
  const int PinA;     // GPIO pin for encoder channel A
  const int PinB;     // GPIO pin for encoder channel B
  volatile long pos;  // Current encoder position (incremented/decremented via ISR)
};

// ----------------------
// Additional Function Declarations (repeated for clarity)
// ----------------------
void doHeartbeat();
void setMotor(int dir, int pwm, int in1, int in2);
void ARDUINO_ISR_ATTR buttonISR(void* arg);
void ARDUINO_ISR_ATTR encoderISR(void* arg);

// ----------------------
// Constants and Configuration
// ----------------------
const int cHeartbeatInterval = 75;        // Interval (ms) for updating the heartbeat LED
const int cSmartLED = 23;                 // GPIO pin connected to the Smart LED (NeoPixel)
const int cSmartLEDCount = 1;             // Number of NeoPixel LEDs used
const long cDebounceDelay = 170;          // Debounce delay for the button (ms)
const int cNumMotors = 2;                 // Number of motors in the robot
const int cIN1Pin[] = { 26, 16 };         // Array: IN1 pins for left and right motors
const int cIN2Pin[] = { 27, 17 };         // Array: IN2 pins for left and right motors
const int cPWMRes = 8;                    // PWM resolution in bits (0-255)
const int cMinPWM = 150;                  // Minimum PWM value that causes the motor to move
const int cMaxPWM = pow(2, cPWMRes) - 1;   // Maximum PWM value (calculated from resolution)
const int cPWMFreq = 20000;               // PWM frequency (Hz)
const int cCountsRev = 1096;              // Encoder pulses per motor revolution
const int cPotPin = 36;                   // GPIO pin for a potentiometer to adjust speed
const int cMotorEnablePin = 39;           // GPIO pin for motor enable switch

// PWM channels for motors and servo
const int motorChannel1 = 0;
const int motorChannel2 = 1;
const int servoChannel  = 2;

// ----------------------
// Global Variables
// ----------------------

// Flags and timing variables
boolean motorsEnabled = true;            // Flag to indicate if motors are enabled
boolean timeUp3sec = false;              // Flag for 3-second timeout
boolean timeUp2sec = false;              // Flag for 2-second timeout
uint32_t lastHeartbeat = 0;              // Timestamp of last heartbeat LED update
uint32_t curMillis = 0;                  // Current time (ms)
uint32_t timerCount3sec = 0;             // Accumulator for 3-second timing
uint32_t timerCount2sec = 0;             // Accumulator for 2-second timing
uint32_t robotModeIndex = 0;             // Current robot operation mode (index)
uint32_t lastTime = 0;                   // Timestamp for tracking motion duration

// Instantiate button and encoder structures
Button modeButton = { 0, 0, 0, false };  // Button on GPIO 0 (active low when pressed)
Encoder encoder[] = { { 35, 32, 0 },     // Left encoder: Channel A on GPIO 35, B on GPIO 32
                      { 33, 25, 0 } };   // Right encoder: Channel A on GPIO 33, B on GPIO 25

// Variables for motor drive control
uint8_t driveSpeed;                      // Motor drive speed (PWM value from 0-255)
uint8_t driveIndex = 0;                  // Index for determining the current drive state
int idel = 0;                            // (Unused variable placeholder)

// ----------------------
// Smart LED (NeoPixel) Setup
// ----------------------
Adafruit_NeoPixel SmartLEDs(cSmartLEDCount, cSmartLED, NEO_RGB + NEO_KHZ800);

// LED brightness levels for the heartbeat effect
unsigned char LEDBrightnessIndex = 0;
unsigned char LEDBrightnessLevels[] = { 0, 0, 0, 5, 15, 30, 45, 60, 75, 90, 105, 120, 135,
                                        150, 135, 120, 105, 90, 75, 60, 45, 30, 15, 5, 0 };

// Colors corresponding to different robot modes (for visual feedback)
uint32_t modeIndicator[6] = {
  SmartLEDs.Color(255, 0, 0),    // Red: Stop mode
  SmartLEDs.Color(0, 255, 0),    // Green: Run mode
  SmartLEDs.Color(0, 0, 255),    // Blue: Empty case (reserved)
  SmartLEDs.Color(255, 255, 0),  // Yellow: Empty case (reserved)
  SmartLEDs.Color(0, 255, 255),  // Cyan: Empty case (reserved)
  SmartLEDs.Color(255, 0, 255)   // Magenta: Empty case (reserved)
};

// ----------------------
// Setup Function
// ----------------------
void setup() {
  Serial.begin(115200);  // Start serial communication for debugging

  // Initialize the Smart LED (NeoPixel)
  SmartLEDs.begin();                                     // Initialize NeoPixel library
  SmartLEDs.clear();                                     // Clear any previous LED state
  SmartLEDs.setPixelColor(0, SmartLEDs.Color(0, 0, 0));  // Set LED to off (black)
  SmartLEDs.setBrightness(0);                            // Set brightness to minimum
  SmartLEDs.show();                                      // Update LED output

  // Set up motors and encoders for each motor
  for (int k = 0; k < cNumMotors; k++) {
    // Attach PWM channels for motor control signals
    ledcAttachChannel(cIN1Pin[k], cPWMFreq, cPWMRes, motorChannel1);  // Attach channel for IN1
    ledcAttachChannel(cIN2Pin[k], cPWMFreq, cPWMRes, motorChannel2);  // Attach channel for IN2

    // Configure encoder pins as inputs
    pinMode(encoder[k].PinA, INPUT);  // Encoder channel A
    pinMode(encoder[k].PinB, INPUT);  // Encoder channel B

    // Attach interrupt to encoder channel A (rising edge detection)
    attachInterruptArg(encoder[k].PinA, encoderISR, &encoder[k], RISING);
  }

  // Configure the pushbutton with an internal pullup resistor
  pinMode(modeButton.pin, INPUT_PULLUP);
  attachInterruptArg(modeButton.pin, buttonISR, &modeButton, FALLING);  // Trigger on falling edge

  // Set up additional inputs for drive control
  pinMode(cPotPin, INPUT);          // Potentiometer for drive speed control
  pinMode(cMotorEnablePin, INPUT);  // Motor enable switch (external pullup is assumed)

  // Attach the servo with its defined pulse range (min and max pulse width)
  myServo.attach(servoPin, minUs, maxUs);
}

// ----------------------
// Main Loop Function
// ----------------------
void loop() {
  // Drive state machine: manages different stages of robot movement and servo position
  switch (driveIndex) {
    case 0:
      // State 0: Waiting period before movement begins
      curMillis = millis();
      if (curMillis > (lastTime + 3000)) driveIndex++;  // Wait 3 seconds
      encoder[1].pos = 0;  // Reset right encoder count
      break;

    case 1:
      // State 1: Move forward while setting servo position to 30°
      myServo.write(30);  // Move servo to 30° position
      setMotor(1, 200, cIN1Pin[0], cIN2Pin[0]);   // Left motor forward at speed 200
      setMotor(-1, 200, cIN1Pin[1], cIN2Pin[1]);  // Right motor reverse at speed 200 (for turning or directional control)
      if (encoder[1].pos > robotEncodeRange) {  // Check if target encoder count is reached
        // Stop motors briefly
        for (int h = 0; h < 5; h++) {
          setMotor(0, 0, cIN1Pin[0], cIN2Pin[0]);
          setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
        }
        driveIndex++;            // Proceed to the next drive state
        lastTime = millis();     // Update lastTime for timing in next state
      }
      break;

    case 2:
      // State 2: Pause for 3 seconds before the next movement
      curMillis = millis();
      if (curMillis > (lastTime + 3000)) driveIndex++;
      break;

    case 3:
      // State 3: Reverse movement with servo reset to 0°
      myServo.write(0);  // Set servo back to 0° position
      setMotor(-1, 200, cIN1Pin[0], cIN2Pin[0]);  // Left motor reverse at speed 200
      setMotor(1, 180, cIN1Pin[1], cIN2Pin[1]);   // Right motor forward at speed 180
      if (encoder[1].pos < 1) {  // Check if right encoder indicates return to starting position
        // Stop motors briefly
        for (int j = 0; j < 3; j++) {
          setMotor(0, 0, cIN1Pin[0], cIN2Pin[0]);
          setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
        }
        driveIndex = 0;             // Reset drive state machine for next cycle
        lastTime = millis();        // Update timing
        robotEncodeRange = robotEncodeRange + encodeInc;  // Increase target encoder count for next cycle
      }
      break;
  }

  // Update the heartbeat LED on each loop iteration
  doHeartbeat();
}

// ----------------------
// Helper Function: doHeartbeat()
// ----------------------
// Updates the Smart LED (NeoPixel) to create a "heartbeat" effect, showing the current robot mode.
void doHeartbeat() {
  curMillis = millis();  // Get current time in milliseconds
  // Check if the heartbeat interval has elapsed
  if ((curMillis - lastHeartbeat) > cHeartbeatInterval) {
    lastHeartbeat = curMillis;  // Update last heartbeat timestamp
    LEDBrightnessIndex++;       // Move to next brightness level in the array
    if (LEDBrightnessIndex >= sizeof(LEDBrightnessLevels)) {  // Loop brightness if necessary
      LEDBrightnessIndex = 0;
    }
    // Set the brightness and color based on the robot mode indicator
    SmartLEDs.setBrightness(LEDBrightnessLevels[LEDBrightnessIndex]);
    SmartLEDs.setPixelColor(0, modeIndicator[robotModeIndex]);
    SmartLEDs.show();  // Update the LED display
  }
}

// ----------------------
// Helper Function: setMotor()
// ----------------------
// Sends control signals to the motor drivers based on desired direction and PWM speed.
void setMotor(int dir, int pwm, int in1, int in2) {
  if (dir == 1) {  // Forward direction
    ledcWrite(in1, pwm);
    ledcWrite(in2, 0);
  } else if (dir == -1) {  // Reverse direction
    ledcWrite(in1, 0);
    ledcWrite(in2, pwm);
  } else {  // Stop the motor
    ledcWrite(in1, 0);
    ledcWrite(in2, 0);
  }
}

// ----------------------
// Interrupt Service Routine (ISR) for Button Press
// ----------------------
// Called when the button is pressed (falling edge). Debounces the button press.
void ARDUINO_ISR_ATTR buttonISR(void* arg) {
  Button* s = static_cast<Button*>(arg);  // Cast the argument to a Button pointer
  uint32_t pressTime = millis();          // Capture the current time
  if (pressTime > s->nextPressTime) {       // Check if debounce delay has passed
    s->numberPresses += 1;                // Increment the press counter
    s->pressed = true;                    // Set the pressed flag
    s->nextPressTime = pressTime + cDebounceDelay;  // Update the next valid press time
  }
}

// ----------------------
// Interrupt Service Routine (ISR) for Encoder
// ----------------------
// Called on a rising edge at the encoder's Channel A; updates encoder position based on Channel B.
void ARDUINO_ISR_ATTR encoderISR(void* arg) {
  Encoder* s = static_cast<Encoder*>(arg);  // Cast the argument to an Encoder pointer
  int b = digitalRead(s->PinB);             // Read the state of encoder Channel B
  if (b > 0) {                              // If Channel B is high (leading edge)
    s->pos++;                               // Increment encoder position
  } else {                                  // If Channel B is low (lagging edge)
    s->pos--;                               // Decrement encoder position
  }
}
