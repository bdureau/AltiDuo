/*
  Model Rocket Dual Altimeter Ver 1.5
  Copyright Boris du Reau 2012-2013

  Modified by BerMud4X4


  DESCRIPTION:
  This firmware controls a dual deployment altimeter using a BMP085/BMP180 pressure sensor
  and an ATmega328 microcontroller. It fires the drogue charge at apogee and the main
  parachute charge at a configurable altitude (50/100/150/200m) before landing.

  HARDWARE CONNECTIONS:
  BMP085/BMP180 Pressure Sensor (GY-65 5V model):
    VCC -> 5.0V
    GND -> Ground
    SCL -> A5 (I2C clock)
    SDA -> A4 (I2C data)
    EOC -> Not used (end of conversion)
    XCLR -> Not used (reset pin)

  Altimeter Board:
    D7  -> Altitude selection jumper 2
    D8  -> Altitude selection jumper 1
    D9  -> Apogee/drogue charge output
    D10 -> Apogee continuity test input
    D11 -> Main continuity test input
    D12 -> Speaker/buzzer output
    D13 -> Main charge output

  FLIGHT SEQUENCE:
  1. Power on: Version beep, previous flight altitude playback
  2. Pre-launch: Continuous continuity checks (beeping status)
  3. Launch detection: Altitude > 20m triggers flight mode
  4. Apogee detection: 10 consecutive descending readings confirms apogee
  5. Drogue deployment: Fire apogee charge for 2 seconds
  6. Main deployment: Fire main charge at configured altitude
  7. Post-flight: Save apogee to EEPROM, continuous altitude beeping
 */

//////////////////////////////////////////////////////////////////////////////
//
//  This is beta, I have not fligh it yet. It could cause premature ejections.
//  Damage your rocket, cause injuries etc...
//  Do not flash your altimeter unless you agree to contribute to the testing
//  and you do understand the risks.
//
/////////////////////////////////////////////////////////////////////////////
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_BMP085.h>

#define MAJOR_VERSION 1
#define MINOR_VERSION 4

// Turn on Serial Console
#define DEBUG //=true

// Use Metric (meters) for altitude reporting
///#define METRIC_UNIT
#undef METRIC_UNIT

// Use altitude reporting format beeping for each digit
#define BEEP_DIGIT
//#undef BEEP_DIGIT

// Use tone command to generate beeps. Undefine if using led for reporting
#define USE_TONE
//#undef USE_TONE

// Timing constants
#define CHARGE_FIRE_DURATION 2000    // Duration to fire pyro charges (ms)
#define CONTINUITY_CHECK_DELAY 500   // Delay between continuity checks (ms)
#define BEEP_SEQUENCE_DELAY 1000     // Delay between altitude beep sequences (ms)
#define APOGEE_BEEP_INITIAL_DELAY 3000  // Initial delay before beeping apogee (ms)

// Altitude thresholds
#define LIFTOFF_THRESHOLD 20         // Meters above ground to detect launch
#define APOGEE_MEASURES_REQUIRED 10  // Consecutive descending readings to confirm apogee

// Kalman filter initialization
#define KALMAN_INIT_SAMPLES 50       // Number of samples for Kalman initialization
#define GROUND_ALTITUDE_SAMPLES 10   // Number of samples for ground altitude calibration

// Safety and sensor validation
#define MAX_ALTITUDE_CHANGE 100      // Maximum altitude change per reading (m) - prevents sensor glitches
#define SENSOR_READ_TIMEOUT 1000     // Timeout for sensor reading (ms)
#define MIN_VALID_ALTITUDE -500      // Minimum valid altitude reading (m ASL)
#define MAX_VALID_ALTITUDE 10000     // Maximum valid altitude reading (m ASL)

#ifdef METRIC_UNIT
#define FEET_IN_METER 1.0
#else
#define FEET_IN_METER 3.28084
#endif

Adafruit_BMP085 bmp;

//ground level altitude
long initialAltitude;
//current altitude
long currAltitude;
//Apogee altitude
long apogeeAltitude;
long mainAltitude;
long liftoffAltitude;
long lastAltitude;
long lastValidAltitude = 0;  // Used for anomaly detection
//Our drogue has been ejected i.e: apogee has been detected
boolean apogeeHasFired = false;
boolean mainHasFired = false;
boolean apogeeSaved = false;
boolean sensorError = false;  // Sensor error flag
//nbr of measures to do so that we are sure that apogee has been reached
unsigned long measures = APOGEE_MEASURES_REQUIRED;
unsigned long mainDeployAltitude;

const int pinAltitude1 = 8;
const int pinAltitude2 = 7;

const int pinApogee = 9;
const int pinMain = 13;
const int pinApogeeContinuity = 10;
const int pinMainContinuity = 11;
const int pinSpeaker = 12;

//Kalman Variables
float f_1=1.00000;  //cast as float
float kalman_x;
float kalman_x_last;
float kalman_p;
float kalman_p_last;
float kalman_k;
float kalman_q;
float kalman_r;
float kalman_x_temp;
float kalman_p_temp;
//end of Kalman Variables

// Forward declarations
boolean isValidAltitudeReading(float altitude);
boolean checkSensorHealth();

void setup()
{
  int val = 0;     // Left jumper value (D8)
  int val1 = 0;    // Right jumper value (D7)

  // Initialize Kalman filter
  KalmanInit();
  
#ifdef DEBUG
  // initialize the serial communication for debuging
  Serial.begin(9600);
#endif
  
  Wire.begin();

  // Pressure Sensor Initialization
  #ifdef DEBUG
  Serial.println("Initializing BMP085 sensor...");
  #endif

  if (!bmp.begin()) {
    #ifdef DEBUG
    Serial.println("ERROR: BMP085 sensor not found!");
    #endif
    sensorError = true;
    // Error beep pattern: 3 rapid beeps repeated
    for(int i = 0; i < 3; i++) {
      shortBeep();
      delay(200);
      shortBeep();
      delay(200);
      shortBeep();
      delay(1000);
    }
    // Halt execution - cannot fly without sensor
    while(1) {
      delay(1000);
    }
  }

  #ifdef DEBUG
  Serial.println("BMP085 sensor OK");
  #endif

  // Verify sensor is providing valid readings
  if (!checkSensorHealth()) {
    #ifdef DEBUG
    Serial.println("ERROR: Sensor health check failed!");
    #endif
    sensorError = true;
    // Error beep pattern: 5 rapid beeps
    for(int i = 0; i < 5; i++) {
      shortBeep();
      delay(150);
    }
    delay(2000);
  }

  //our drogue has not been fired
  apogeeHasFired = false;
  mainHasFired = false;
  
  //Initialise the output pin
  pinMode(pinApogee, OUTPUT);
  pinMode(pinMain, OUTPUT);
  pinMode(pinSpeaker, OUTPUT);
  
  pinMode(pinAltitude1, INPUT);
  pinMode(pinAltitude2, INPUT);
  
  pinMode(pinApogeeContinuity, INPUT);
  pinMode(pinMainContinuity, INPUT);
  //Make sure that the output are turned off
  digitalWrite(pinApogee, LOW);
  digitalWrite(pinMain, LOW);
  digitalWrite(pinSpeaker, LOW);
  
  //initialisation give the version of the altimeter
  //One long beep per major number and One short beep per minor revision
  //For example version 1.2 would be one long beep and 2 short beep
  beepAltiVersion(MAJOR_VERSION,MINOR_VERSION);
 
 
  // Read in the previous altitude
  int previousApogee = readPreviousApogee();
  if (previousApogee > 0 ) {

    previousApogee *= FEET_IN_METER;
   for( int repeat =0; repeat < 2; repeat++) {   
    #ifdef BEEP_DIGIT 
      beepAltitudeNew(previousApogee);
    #else
      beepAltitude(previousApogee);
    #endif

    delay(1000);
   }
  }
  
  // Read jumpers to configure main deployment altitude
  // On the AltiDuo: jumper open = 0, jumper closed = 1
  // val = left jumper (D8), val1 = right jumper (D7)
  val = digitalRead(pinAltitude1);
  val1 = digitalRead(pinAltitude2);

  // Jumper configuration:
  // Both open (0,0)    -> 50m
  // Left open (0,1)    -> 100m (default)
  // Right open (1,0)   -> 150m
  // Both closed (1,1)  -> 200m
  if(val == 0 && val1 == 0)
  {
    mainDeployAltitude = 50;
  }
  else if(val == 0 && val1 == 1)
  {
    mainDeployAltitude = 100;
  }
  else if(val == 1 && val1 == 0)
  {
    mainDeployAltitude = 150;
  }
  else // val == 1 && val1 == 1
  {
    mainDeployAltitude = 200;
  }
  // let's do some dummy altitude reading
  // to initialise the Kalman filter
  for (int i=0; i<KALMAN_INIT_SAMPLES; i++){
    KalmanCalc(bmp.readAltitude());
   }
  //let's read the launch site altitude
  long sum = 0;
  long curr = 0;
  for (int i=0; i<GROUND_ALTITUDE_SAMPLES; i++){
    curr = KalmanCalc(bmp.readAltitude());
    sum += curr;
    delay(50);
  }
  initialAltitude = (sum / GROUND_ALTITUDE_SAMPLES);

  lastAltitude = 0;

  liftoffAltitude = LIFTOFF_THRESHOLD;

}

void loop()
{
  // Read current altitude with validation
  float rawAltitude = bmp.readAltitude();

  // Validate altitude reading
  if (!isValidAltitudeReading(rawAltitude)) {
    #ifdef DEBUG
    Serial.print("Invalid altitude reading: ");
    Serial.println(rawAltitude);
    #endif
    // Use last valid altitude instead of bad reading
    rawAltitude = lastValidAltitude;
  } else {
    lastValidAltitude = rawAltitude;
  }

  // Read current altitude (Kalman filtered, relative to ground)
  currAltitude = (KalmanCalc(rawAltitude) - initialAltitude);

  #ifdef DEBUG
  // Log altitude every loop iteration for debugging
  static unsigned long lastDebugTime = 0;
  if (millis() - lastDebugTime > 1000) {  // Log every second
    Serial.print("Altitude: ");
    Serial.print(currAltitude);
    Serial.print("m, Raw: ");
    Serial.println(rawAltitude);
    lastDebugTime = millis();
  }
  #endif

  // PRE-LAUNCH: Perform continuity checks if still on ground
  if (currAltitude <= liftoffAltitude)
  {
    continuityCheck(pinApogeeContinuity, 1);
    delay(CONTINUITY_CHECK_DELAY);
    continuityCheck(pinMainContinuity, 2);
    delay(CONTINUITY_CHECK_DELAY);
  }

  // FLIGHT MODE: Detect apogee after liftoff
  if(currAltitude > liftoffAltitude)
  {
    // Check if we're descending
    if (currAltitude < lastAltitude)
    {
      measures = measures - 1;
      if (measures == 0)
      {
        // APOGEE CONFIRMED: Fire drogue charge
        digitalWrite(pinApogee, HIGH);
        delay(CHARGE_FIRE_DURATION);
        apogeeHasFired = true;
        digitalWrite(pinApogee, LOW);
        apogeeAltitude = currAltitude;
      }
    }
    else
    {
      // Still ascending or level - reset counter
      lastAltitude = currAltitude;
      measures = APOGEE_MEASURES_REQUIRED;
    }
  }

 
  // MAIN DEPLOYMENT: Fire main charge at configured altitude during descent
  if ((currAltitude < mainDeployAltitude) && apogeeHasFired && !mainHasFired)
  {
    digitalWrite(pinMain, HIGH);
    delay(CHARGE_FIRE_DURATION);
    mainHasFired = true;
    mainAltitude = currAltitude;
    digitalWrite(pinMain, LOW);
  }

  // POST-FLIGHT: Save apogee and beep altitude continuously
  if(apogeeHasFired && mainHasFired)
  {
    // Save apogee to EEPROM (only once, with wear protection)
    if(!apogeeSaved) {
      writePreviousApogee(apogeeAltitude);
      apogeeSaved = true;
    }

    // Continuous altitude reporting
    beginBeepSeq();

    #ifdef BEEP_DIGIT
      beepAltitudeNew(apogeeAltitude * FEET_IN_METER);
    #else
      beepAltitude(apogeeAltitude * FEET_IN_METER);
    #endif

    delay(BEEP_SEQUENCE_DELAY);
  }
}

void continuityCheck(int pin, int beeps)
{
    #ifdef DEBUG
    Serial.print("continuity check pin:" );
    Serial.print(pin);
    Serial.print(" beeps:");
    Serial.println(beeps);
    #endif

  int val = 0;     // variable to store the read value
  // read the input pin to check the continuity if apogee has not fired
  if (apogeeHasFired == false )
  {
    val = digitalRead(pin);
    #ifdef DEBUG
    Serial.print("   value:" );
    Serial.println(val);
    #endif
    if (val == 0)
    {
      longBeepRepeat(beeps);
    }
    else
    {
      shortBeepRepeat(beeps);
    }
  }
}


///////////////////////////////////////////////////////////////
// fonction to beep the altitude in feet or meter
//
///////////////////////////////////////////////////////////
void beepAltitude(long altitude)
{
  int nbrLongBeep=0;
  int nbrShortBeep=0;
  int i;
  
  // this is the last thing that I need to write, some code to beep the altitude
  //altitude is in meters
  //find how many digits
  if(altitude > 99)
  {
    // 1 long beep per hundred meter
    nbrLongBeep= int(altitude /100);
    //then calculate the number of short beep
    nbrShortBeep = (altitude - (nbrLongBeep * 100)) / 10;
  } 
  else
  {
    nbrLongBeep = 0;
    nbrShortBeep = (altitude/10);
  }
  if (nbrLongBeep > 0) {
    shortBeepRepeat( nbrLongBeep );
  }

  if (nbrShortBeep > 0) {
    shortBeepRepeat( nbrShortBeep );
  }
  
  delay(5000);

}

void longBeepRepeat( int digit ) {
    #ifdef DEBUG
    Serial.println("longBeepRepeat: " );
    Serial.println( digit);
    #endif
  int i;
  for( i=0; i< digit; i++ ) {
    if( i > 0 ) {
      delay(250);
    }
    longBeep();
  }
}

void shortBeepRepeat( int digit ) {
    #ifdef DEBUG
    Serial.println("shortBeepRepeat: " );
    Serial.println( digit);
    #endif
  int i;
  for( i=0; i< digit; i++ ) {
    if( i > 0 ) {
      delay(250);
    }
    shortBeep();
  }
}

void beginBeepSeq()
{
  int i=0;
  #ifdef USE_TONE
    for (i=0; i<10;i++)
    {
      tone(pinSpeaker, 1600,1000);
      delay(50);
      noTone(pinSpeaker);
    }
    delay(1000);
  #endif
}
void longBeep()
{
    #ifdef DEBUG
    Serial.println("<<longBeep>>" );
    #endif
  #ifdef USE_TONE
    tone(pinSpeaker, 600,1000);
    delay(1000);
    noTone(pinSpeaker);
  #else
    digitalWrite(pinSpeaker, 1); // Toggle on/off
    delay(1000);
    digitalWrite(pinSpeaker, 0);
  #endif
}
void shortBeep()
{
    #ifdef DEBUG
    Serial.println("<<shortBeep>>" );
    #endif
  #ifdef USE_TONE
    tone(pinSpeaker, 600, 250);
    delay(250);
    noTone(pinSpeaker);
  #else
    digitalWrite(pinSpeaker, 1);
    delay(250);
    digitalWrite(pinSpeaker, 0);
  #endif
}

//================================================================
// Kalman Filter Functions
//================================================================
// The Kalman filter smooths sensor noise from the BMP085 pressure sensor
// for more reliable altitude readings and apogee detection.
//
// Usage: Call KalmanInit() once in setup(), then call KalmanCalc()
// repeatedly with each new altitude reading.
//================================================================

void KalmanInit()
{
   // Filter parameters - optimized for BMP085 pressure sensor noise
   kalman_q = 4.0001;   // Process variance (higher = trust measurements more)
   kalman_r = 0.20001;  // Measurement variance (lower = trust measurements more)

   kalman_x = 0;
   kalman_p = 0;
   kalman_x_temp = 0;
   kalman_p_temp = 0;

   kalman_x_last = 0;
   kalman_p_last = 0;
}

// Calculates and returns Kalman-filtered altitude
// Input: Raw altitude reading from sensor (ASL - Above Sea Level)
// Output: Smoothed altitude value
float KalmanCalc(float altitude)
{
   // Prediction step
   kalman_x_temp = kalman_x_last;
   kalman_p_temp = kalman_p_last + kalman_r;

   // Update step
   kalman_k = (f_1 / (kalman_p_temp + kalman_q)) * kalman_p_temp;
   kalman_x = kalman_x_temp + (kalman_k * (altitude - kalman_x_temp));
   kalman_p = (f_1 - kalman_k) * kalman_p_temp;

   // Save state for next iteration
   kalman_x_last = kalman_x;
   kalman_p_last = kalman_p;

   return kalman_x;
}  

void beepAltiVersion (int majorNbr, int minorNbr)
{
    #ifdef DEBUG
    Serial.println("Major Version:");
    Serial.println( majorNbr);
    Serial.println("Minor Version:");
    Serial.println( minorNbr);
    #endif

  longBeepRepeat(majorNbr);
  delay(250);
  shortBeepRepeat(minorNbr);
  delay(1000);
}

/*************************************************************************

 The following is some Code written by Leo Nutz and modified so that it works
  Output the maximum achieved altitude (apogee) via flashing LED / Buzzer

 *************************************************************************/
void beepAltitudeNew(uint32_t value)
{
  char Apogee_String[6];                        // Create an array with a buffer of 6 digits (5 digits + null terminator)

  ultoa(value, Apogee_String, 10);              // Convert unsigned long to string array, radix 10 for decimal
  uint8_t length = strlen(Apogee_String);       // Get string length

  delay(APOGEE_BEEP_INITIAL_DELAY);             // Pause before beeping sequence

  for(uint8_t i = 0; i < length; i++ )
  {
    delay(BEEP_SEQUENCE_DELAY);                 // Pause 1 second for every digit output

    uint8_t digit = (Apogee_String[i] - '0');   // Convert ASCII to actual numerical digit
    if (digit == 0) {
      longBeepRepeat(1);                        // Beep once long for zero
    } else {
      shortBeepRepeat(digit);                   // Beep N times for digit N
    }
  }
}

//================================================================
// Sensor Validation Functions
//================================================================

// Validates that altitude reading is within reasonable bounds
// and hasn't changed too drastically from last reading
boolean isValidAltitudeReading(float altitude) {
  // Check if reading is within absolute bounds
  if (altitude < MIN_VALID_ALTITUDE || altitude > MAX_VALID_ALTITUDE) {
    return false;
  }

  // Check for excessive change from last reading (sensor glitch detection)
  if (lastValidAltitude != 0) {  // Skip check on first reading
    float altitudeChange = abs(altitude - lastValidAltitude);
    if (altitudeChange > MAX_ALTITUDE_CHANGE) {
      #ifdef DEBUG
      Serial.print("Excessive altitude change detected: ");
      Serial.print(altitudeChange);
      Serial.println("m");
      #endif
      return false;
    }
  }

  return true;
}

// Checks sensor health by taking multiple readings
// and verifying they are consistent and valid
boolean checkSensorHealth() {
  float readings[5];
  float sum = 0;

  // Take 5 readings
  for (int i = 0; i < 5; i++) {
    readings[i] = bmp.readAltitude();
    delay(100);

    // Check if reading is in valid range
    if (readings[i] < MIN_VALID_ALTITUDE || readings[i] > MAX_VALID_ALTITUDE) {
      #ifdef DEBUG
      Serial.print("Reading out of range: ");
      Serial.println(readings[i]);
      #endif
      return false;
    }
    sum += readings[i];
  }

  // Calculate average and check variance
  float average = sum / 5.0;
  float maxDeviation = 0;

  for (int i = 0; i < 5; i++) {
    float deviation = abs(readings[i] - average);
    if (deviation > maxDeviation) {
      maxDeviation = deviation;
    }
  }

  // If readings vary by more than 50m, sensor might be faulty
  if (maxDeviation > 50) {
    #ifdef DEBUG
    Serial.print("Excessive variance in readings: ");
    Serial.println(maxDeviation);
    #endif
    return false;
  }

  #ifdef DEBUG
  Serial.print("Sensor health OK. Avg: ");
  Serial.print(average);
  Serial.print("m, Max deviation: ");
  Serial.println(maxDeviation);
  #endif

  // Initialize lastValidAltitude with first valid reading
  lastValidAltitude = average;

  return true;
}

//================================================================
// EEPROM Storage Functions
//================================================================

#define CONFIG_START 32

struct ConfigStruct {
  char app[7];
  int  majorVersion;
  int  minorVersion;
  int  altitude;
  int  cksum;  
};

int readPreviousApogee() {

  ConfigStruct config;

  int i;
  for(i = 0; i < sizeof(config); i++) {
    *((char*)&config + i) = EEPROM.read(CONFIG_START + i);
  }
  // Verify configuration integrity
  if (strcmp("AltDuo", config.app) != 0) {
    return -1;
  }
  if (config.majorVersion != MAJOR_VERSION) {
    return -1;
  }
  if (config.minorVersion != MINOR_VERSION) {
    return -1;
  }
  if (config.cksum != 0xBA) {
    return -1;
  }

  return config.altitude;

}

void writePreviousApogee(int altitude) {
  // Read existing config to check if we need to update (EEPROM wear protection)
  int previousAltitude = readPreviousApogee();

  // Only write if altitude has changed or if config is invalid
  if (previousAltitude == altitude) {
    #ifdef DEBUG
    Serial.println("Apogee unchanged, skipping EEPROM write");
    #endif
    return;
  }

  ConfigStruct config;
  config.app[0] = 'A';
  config.app[1] = 'l';
  config.app[2] = 't';
  config.app[3] = 'D';
  config.app[4] = 'u';
  config.app[5] = 'o';
  config.app[6] = 0;
  config.majorVersion = MAJOR_VERSION;
  config.minorVersion = MINOR_VERSION;
  config.cksum = 0xBA;
  config.altitude = altitude;

  int i;
  for(i = 0; i < sizeof(config); i++) {
    EEPROM.write(CONFIG_START + i, *((char*)&config + i));
  }

  #ifdef DEBUG
  Serial.print("Apogee saved to EEPROM: ");
  Serial.println(altitude);
  #endif
}

