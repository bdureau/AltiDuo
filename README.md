# AltiDuo (firmware)
Atmel ATmega328 firmware for the AltiDuo a dual deployment rocket altimeter board.
A standard dual altimeter that fire a charge at apogee and a second one 50, 100,150 or 200 meters before reaching the ground.
It also has some standard features such as charges continuity test and beeping the apogee altitude.
This is an Arduino compatible board so you can use the [Arduino](https://www.arduino.cc/) framework to modify the program and hence customize your altimeter.
<img src="/pictures/altiDuo_kit.jpg" width="49%">

# Building the code
You will need to download the Arduino ide from the [Arduino web site](https://www.arduino.cc/). 
You have to load the Arduino Uno boot loader to your ATmega328 micro controller. 
Make sure that you download the [support library](https://github.com/bdureau/AltimetersLibs) for the BMP085 sensor and copy them to the Arduino library folder. To compile it you need to choose the Arduino Uno board and the correct USB port.
You will need to use a USB/TTL adapter to connect the altimeter to your computer, refer to the documentation.
<img src="/pictures/ttl_cable.JPG" width="49%"> <img src="/pictures/cp2102-.jpg" width="49%">

# Modifying the firmware
Note that this kit is very convenient if you want to learn how the firmware works. It is very easy to upload the firmware. 

# Hardware
If you do not have the board, you could even run that code without any modifications on an Arduino Uno, nano or pro. You will just need to attach a BMP085 or BMP180 pressure sensor to your Arduino board and few other componants. 

# Quick altimeter Presentation
You can take a look at the following YouTube video for a quick overview of the altimeter
[![IMAGE ALT TEXT HERE](https://img.youtube.com/vi/tyCT6ZZCWO4/0.jpg)](https://www.youtube.com/watch?v=tyCT6ZZCWO4)

---

# Enhanced Version 1.5 - Improvements by BerMud4X

This fork includes significant improvements to the original AltiDuo firmware, focusing on code quality, sensor robustness, and safety features.

## Version 1.5 - Sensor Robustness & Reliability

### Sensor Health Verification
- **Startup sensor check**: Validates BMP085/BMP180 sensor at boot with 5 readings
- **Consistency verification**: Ensures sensor readings vary by less than 50m during initialization
- **Error detection patterns**:
  - 3 rapid beeps repeated = Sensor not found (halts execution)
  - 5 rapid beeps = Sensor health check failed (warning)

### Runtime Sensor Validation
- **Reading validation**: Each altitude reading is checked for validity
- **Bounds checking**: Readings must be within -500m to 10000m ASL
- **Glitch detection**: Rejects readings that change more than 100m between iterations
- **Fallback mechanism**: Uses last valid reading when invalid data is detected

### Enhanced Debug Logging (DEBUG mode)
- Altitude logged every second with raw and filtered values
- State transition logging (liftoff, apogee, main deployment)
- Invalid sensor readings logged with details
- Descent counter displayed during apogee detection

## Version 1.5 - Code Quality & Bug Fixes

### Critical Bug Fixes
- Fixed missing semicolon in `shortBeep()` function (line 406)
- Corrected double condition check in `beepAltitudeNew()` (line 493)
- Fixed `writePreviousApogee()` return type (changed from int to void)

### EEPROM Wear Protection
- Added intelligent EEPROM write protection
- Only writes when apogee value has changed
- Prevents unnecessary writes that reduce EEPROM lifespan (100,000 write cycles limit)

### Code Maintainability
- **Named constants**: Replaced all magic numbers with descriptive constants
  - `CHARGE_FIRE_DURATION` (2000ms)
  - `CONTINUITY_CHECK_DELAY` (500ms)
  - `LIFTOFF_THRESHOLD` (20m)
  - `APOGEE_MEASURES_REQUIRED` (10)
  - `KALMAN_INIT_SAMPLES` (50)
  - And many more...
- **Variable initialization**: All global variables properly initialized
- **Code comments**: Comprehensive documentation of flight sequence and algorithms
- **Boolean simplification**: Cleaner comparisons (`!mainHasFired` instead of `mainHasFired == false`)

### Improved Code Structure
- Jumper logic converted to `if-else if-else` chain for clarity
- Detailed comments explaining jumper configuration (50m/100m/150m/200m)
- Better organized function sections with clear headers
- Enhanced Kalman filter documentation

## Configuration Constants

All configurable parameters are now defined as constants at the top of the file for easy customization:

**Timing:**
- `CHARGE_FIRE_DURATION`: Pyro charge duration (default: 2000ms)
- `CONTINUITY_CHECK_DELAY`: Delay between continuity checks (default: 500ms)
- `BEEP_SEQUENCE_DELAY`: Delay between altitude beeps (default: 1000ms)
- `APOGEE_BEEP_INITIAL_DELAY`: Initial delay before beeping (default: 3000ms)

**Safety & Validation:**
- `MAX_ALTITUDE_CHANGE`: Maximum valid altitude change per reading (default: 100m)
- `MIN_VALID_ALTITUDE`: Minimum valid altitude reading (default: -500m ASL)
- `MAX_VALID_ALTITUDE`: Maximum valid altitude reading (default: 10000m ASL)
- `LIFTOFF_THRESHOLD`: Minimum altitude to trigger flight mode (default: 20m)
- `APOGEE_MEASURES_REQUIRED`: Consecutive descending readings to confirm apogee (default: 10)

**Kalman Filter:**
- `KALMAN_INIT_SAMPLES`: Number of samples for filter initialization (default: 50)
- `GROUND_ALTITUDE_SAMPLES`: Number of samples for ground calibration (default: 10)

## Safety Features

- **20m liftoff threshold**: Prevents accidental deployment on the ground
- **10 consecutive descending readings**: Required to confirm apogee and prevent false triggers
- **Sensor validation**: Rejects anomalous readings to prevent deployment errors
- **EEPROM protection**: Minimizes wear on non-volatile memory
- **Comprehensive error detection**: Multiple layers of safety checks

## Compatibility

All improvements maintain full backward compatibility with the original AltiDuo hardware. No hardware modifications required.
