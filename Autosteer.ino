/*
   UDP Autosteer code for Teensy 4.1
   For AgOpenGPS
   01 Feb 2022
   Like all Arduino code - copied from somewhere else :)
   So don't claim it as your own
*/

#define AUTOZERO_SPEED_SLOW 3.0f  // [km/h]
#define AUTOZERO_SPEED_FAST 12.0f // [km/h]
#define AUTOZERO_TIME_SLOW_MS 500 // [ms]
#define AUTOZERO_TIME_FAST_MS 300 // [ms]

// -----------------------------------------------------------------------
// WAS FREEZE – zamrażanie kąta skrętu na postoju (bez skoku przy odmrożeniu)
// -----------------------------------------------------------------------
#define FREEZE_SPEED_KMH 0.6f
#define FREEZE_TIME_MS 500
#define THAW_RATE_DPS 0.5f

static bool wasFrozen = false;
static float frozenWAS = 0.0f;
static float frozenDeltaBase = 0.0f;
static uint32_t stillStartMs = 0;
static float lastDeltaBase = 0.0f;
static uint32_t lastDeltaMs = 0;

////////////////// User Settings /////////////////////////

// How many degrees before decreasing Max PWM
#define LOW_HIGH_DEGREES 1.5

/*  PWM Frequency ->
	 490hz (default) = 0
	 122hz = 1
	 3921hz = 2
*/
#define PWM_Frequency 1

// WAS Calabration
float inputWAS[] = {-50.00, -45.0, -40.0, -35.0, -30.0, -25.0, -20.0, -15.0, -10.0, -5.0, 0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0}; // Input WAS do not adjust
float outputWAS[] = {-50.00, -45.0, -40.0, -35.0, -30.0, -25.0, -20.0, -15.0, -10.0, -5.0, 0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0};

/////////////////////////////////////////////

// if not in eeprom, overwrite
#define EEP_Ident 2400

//   ***********  Motor drive connections  **************888
// Connect ground only for cytron, Connect Ground and +5v for IBT2

// Dir1 for Cytron Dir, Both L and R enable for IBT2
#define DIR1_RL_ENABLE 32

// PWM1 for Cytron PWM, Left PWM for IBT2
#define PWM1_LPWM 2

// Not Connected for Cytron, Right PWM for IBT2
#define PWM2_RPWM 3

//--------------------------- Switch Input Pins ------------------------
#define STEERSW_PIN 4
#define WORKSW_PIN 34

// Define sensor pin for current or pressure sensor
#define CURRENT_SENSOR_PIN A17
#define PRESSURE_SENSOR_PIN A10

#define CONST_180_DIVIDED_BY_PI 57.2957795130823

#include <Wire.h>
#include <EEPROM.h>

#include <IPAddress.h>

// ethernet
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>

// uint8_t Ethernet::buffer[200]; // udp send and receive buffer
uint8_t autoSteerUdpData[serial_buffer_size]; // Buffer For Receiving UDP Data

// loop time variables in microseconds
const uint16_t LOOP_TIME = 25; // 40Hz
uint32_t autsteerLastTime = LOOP_TIME;
uint32_t currentTime = LOOP_TIME;

const uint16_t WATCHDOG_THRESHOLD = 100;
const uint16_t WATCHDOG_FORCE_VALUE = WATCHDOG_THRESHOLD + 2; // Should be greater than WATCHDOG_THRESHOLD
uint8_t watchdogTimer = WATCHDOG_FORCE_VALUE;

// Heart beat hello AgIO
uint8_t helloFromIMU[] = {128, 129, 121, 121, 5, 0, 0, 0, 0, 0, 71};
uint8_t helloFromAutoSteer[] = {0x80, 0x81, 126, 126, 5, 0, 0, 0, 0, 0, 71};
int16_t helloSteerPosition = 0;

// fromAutoSteerData FD 253 - ActualSteerAngle*100 -5,6, SwitchByte-7, pwmDisplay-8
uint8_t PGN_253[] = {0x80, 0x81, 126, 0xFD, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0xCC};
int8_t PGN_253_Size = sizeof(PGN_253) - 1;

// fromAutoSteerData FD 250 - sensor values etc
uint8_t PGN_250[] = {0x80, 0x81, 126, 0xFA, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0xCC};
int8_t PGN_250_Size = sizeof(PGN_250) - 1;
uint8_t aog2Count = 0;
float sensorReading;
float sensorSample;

elapsedMillis gpsSpeedUpdateTimer = 0;

// EEPROM
int16_t EEread = 0;

// Relays
bool isRelayActiveHigh = true;
uint8_t relay = 0, relayHi = 0, uTurn = 0;
uint8_t tram = 0;

// Switches
uint8_t steerSwitch = 1, switchByte = 0;

// On Off
uint8_t guidanceStatus = 0;
uint8_t prevGuidanceStatus = 0;
bool guidanceStatusChanged = false;

// speed sent as *10
float gpsSpeed = 0;

// steering variables
float steerAngleActual = 0;
float steerAngleSetPoint = 0; // the desired angle from AgOpen
int16_t steeringPosition = 0; // from steering sensor
float steerAngleError = 0;	  // setpoint - actual

// pwm variables
int16_t pwmDrive = 0, pwmDisplay = 0;
float pValue = 0;
float errorAbs = 0;
float highLowPerDeg = 0;

// Steer switch button  ***********************************************************************************************************
uint8_t currentState = 1, reading, previous = 0;
uint8_t pulseCount = 0; // Steering Wheel Encoder
bool encEnable = false; // debounce flag
uint8_t thisEnc = 0, lastEnc = 0;

// Variables for settings
struct Storage
{
	uint8_t Kp = 40;	 // proportional gain
	uint8_t lowPWM = 10; // band of no action
	int16_t wasOffset = 0;
	uint8_t minPWM = 9;
	uint8_t highPWM = 60; // max PWM value
	float steerSensorCounts = 30;
	float AckermanFix = 1; // sent as percent
};
Storage steerSettings; // 11 bytes

// Variables for settings - 0 is false
struct Setup
{
	uint8_t InvertWAS = 0;
	uint8_t IsRelayActiveHigh = 0; // if zero, active low (default)
	uint8_t MotorDriveDirection = 0;
	uint8_t SingleInputWAS = 1;
	uint8_t CytronDriver = 1;
	uint8_t SteerSwitch = 0; // 1 if switch selected
	uint8_t SteerButton = 0; // 1 if button selected
	uint8_t ShaftEncoder = 0;
	uint8_t PressureSensor = 0;
	uint8_t CurrentSensor = 0;
	uint8_t PulseCountMax = 5;
	uint8_t IsDanfoss = 0;
	uint8_t IsUseY_Axis = 0; // Set to 0 to use X Axis, 1 to use Y avis
};
Setup steerConfig; // 9 bytes

void steerConfigInit()
{
	if (steerConfig.CytronDriver)
	{
		pinMode(PWM2_RPWM, OUTPUT);
	}
}

void steerSettingsInit()
{
	// for PWM High to Low interpolator
	highLowPerDeg = ((float)(steerSettings.highPWM - steerSettings.lowPWM)) / LOW_HIGH_DEGREES;
}

void autosteerSetup()
{

	// keep pulled high and drag low to activate, noise free safe
	pinMode(STEERSW_PIN, INPUT_PULLUP);

	// set up communication
	Wire1.end();
	Wire1.begin();

	// 50Khz I2C
	// TWBR = 144;   //Is this needed?

	EEPROM.get(0, EEread); // read identifier

	if (EEread != EEP_Ident) // check on first start and write EEPROM
	{
		EEPROM.put(0, EEP_Ident);
		EEPROM.put(10, steerSettings);
		EEPROM.put(40, steerConfig);
		EEPROM.put(60, networkAddress);
	}
	else
	{
		EEPROM.get(10, steerSettings); // read the Settings
		EEPROM.get(40, steerConfig);
		EEPROM.get(60, networkAddress);
	}

	steerSettingsInit();
	steerConfigInit();

	if (Autosteer_running)
	{
		Serial.println("Autosteer running, waiting for AgOpenGPS");
	}
	else
	{
		Autosteer_running = false; // Turn off auto steer if no ethernet (Maybe running T4.0)
		//    if(!Ethernet_running)Serial.println("Ethernet not available");
		Serial.println("Autosteer disabled, GPS only mode");
		return;
	}
} // End of Setup

void autosteerLoop()
{

	ReceiveUdp();
	KeyaBus_Receive();

	// Loop triggers every 100 msec and sends back gyro heading, and roll, steer angle etc
	currentTime = systick_millis_count;

	if (currentTime - autsteerLastTime >= LOOP_TIME)
	{
		autsteerLastTime = currentTime;

		// reset debounce
		encEnable = true;

		// If connection lost to AgOpenGPS, the watchdog will count up and turn off steering
		if (watchdogTimer++ > 250)
		{
			watchdogTimer = WATCHDOG_FORCE_VALUE;
			steerSwitch = 1; // reset values like it turned off
			currentState = 1;
			gpsSpeed = 0;
		}

		// Engage steering via 1 PCB Button or 2 Tablet

		// 1 PCB Button pressed?
		reading = digitalRead(STEERSW_PIN);
		if (steerConfig.SteerSwitch == 1)
		{
			// Switch is off so reset ready for next switch on
			if (reading == HIGH)
			{
				currentState = 1;
				steerSwitch = 1;
				previous = reading;
			}
		}

		// 2 Has tablet button been pressed?
		if (guidanceStatusChanged)
		{
			if (guidanceStatus == 1) // Must have changed Off >> On
			{
				currentState = 0;
				steerSwitch = 0;
			}
		}

		// If AOG has stopped steering, wait then turn off steerswitch ready for next engage.
		static int switchCounter = 0;

		if (steerSwitch == 0 && guidanceStatus == 0)
		{
			if (switchCounter++ > 30)
			{
				currentState = 1;
				steerSwitch = 1;
			}
		}
		else
		{
			switchCounter = 0;
		}

		// Arduino software button code
		if (reading == LOW && previous == HIGH)
		{
			if (currentState == 1)
			{
				currentState = 0;
				steerSwitch = 0;
			}
			else
			{
				currentState = 1;
				steerSwitch = 1;
			}
		}
		previous = reading;

		// Encoder sensor?
		if (steerConfig.ShaftEncoder && pulseCount >= steerConfig.PulseCountMax)
		{
			steerSwitch = 1;
			currentState = 1;
			previous = 0;
		}

		// Pressure sensor?
		if (steerConfig.PressureSensor)
		{
			sensorSample = (float)analogRead(PRESSURE_SENSOR_PIN);
			sensorSample *= 0.25;
			sensorReading = sensorReading * 0.6 + sensorSample * 0.4;
			if (sensorReading >= steerConfig.PulseCountMax)
			{
				steerSwitch = 1;
				currentState = 1;
				previous = 0;
			}
		}

		// Current sensor?
		if (steerConfig.CurrentSensor)
		{
			if (keyaDetected)
			{
				if (sensorReading >= steerConfig.PulseCountMax)
				{
					steerSwitch = 1;
					currentState = 1;
					previous = 0;
				}
			}
			else
			{
				sensorSample = (float)analogRead(CURRENT_SENSOR_PIN);
				sensorSample = (abs(775 - sensorSample)) * 0.5;
				sensorReading = sensorReading * 0.7 + sensorSample * 0.3;
				sensorReading = min(sensorReading, 255);

				if (sensorReading >= steerConfig.PulseCountMax)
				{
					steerSwitch = 1;
					currentState = 1;
					previous = 0;
				}
			}
		}

		switchByte = 0;
		switchByte |= (1 << 2);			  // fake remote open in bit 2
		switchByte |= (steerSwitch << 1); // put steerswitch status in bit 1 position

		// ** TM171 and BNORVX Yaw/heading
		float yawCh_raw = TM1_YawDeg;				 // TM171 chassis
		float yawKn_raw = bnoDataWAS.yawX10 / 10.0f; // BNO WAS zwrotnica

		if (useBNO08xRVC_WAS)
		{
			// ---- Integrator chassis (TM171) ----
			static bool yawCh_init = false;
			static float yawCh_prev = 0.0f;
			static float yawCh_integ = 0.0f;

			if (!yawCh_init)
			{
				yawCh_prev = yawCh_raw;
				yawCh_integ = 0.0f;
				yawCh_init = true;
			}

			float dYawCh = yawCh_raw - yawCh_prev;
			while (dYawCh > 180.0f)
				dYawCh -= 360.0f;
			while (dYawCh < -180.0f)
				dYawCh += 360.0f;

			// TM171 drift correction: do a full 360° rotation, measure the error and enter it.
			const float CH_DRIFT_LEFT_360 = 0.0f;
			const float CH_DRIFT_RIGHT_360 = 0.0f;

			if (dYawCh > 0)
				yawCh_integ += dYawCh * (1.0f - CH_DRIFT_RIGHT_360 / 360.0f);
			else
				yawCh_integ += dYawCh * (1.0f - CH_DRIFT_LEFT_360 / 360.0f);
			yawCh_prev = yawCh_raw;

			// ---- Integrator knuckle (BNO RVC) ----
			static bool yawKn_init = false;
			static float yawKn_prev = 0.0f;
			static float yawKn_integ = 0.0f;

			if (!yawKn_init)
			{
				yawKn_prev = yawKn_raw;
				yawKn_integ = 0.0f;
				yawKn_init = true;
			}

			float dYawKn = yawKn_raw - yawKn_prev;
			while (dYawKn > 180.0f)
				dYawKn -= 360.0f;
			while (dYawKn < -180.0f)
				dYawKn += 360.0f;

			// BNO WAS drift correction: do a full 360° rotation, measure the error and enter it.
			const float KN_DRIFT_LEFT_360 = 0.0f;
			const float KN_DRIFT_RIGHT_360 = 0.0f;

			if (dYawKn > 0)
				yawKn_integ += dYawKn * (1.0f - KN_DRIFT_RIGHT_360 / 360.0f);
			else
				yawKn_integ += dYawKn * (1.0f - KN_DRIFT_LEFT_360 / 360.0f);
			yawKn_prev = yawKn_raw;

			// ---- Delta = kąt skrętu ----
			float deltaBase = yawKn_integ - yawCh_integ;
			while (deltaBase > 180.0f)
				deltaBase -= 360.0f;
			while (deltaBase < -180.0f)
				deltaBase += 360.0f;

			float delta = deltaBase;
			if (steerConfig.InvertWAS)
				delta *= -1.0f;

			// CPD: steerSensorCounts slider in AOG → range 70%–130%
			float cpdScale = 0.7f + ((float)steerSettings.steerSensorCounts / 255.0f) * 0.6f;
			delta *= cpdScale;

			steerAngleActual = delta - wasOffsetF;

			if (steerAngleActual < 0.0f)
				steerAngleActual *= steerSettings.AckermanFix;

			//Serial.println(String(yawKn_raw) + " " + String(steerAngleActual));
			// =================================================================
			// WAS FREEZE – no drift when stationary, no jump when thawing
			// =================================================================
			{
				uint32_t nowMs = millis();
				float deltaRate = 0.0f;
				if (lastDeltaMs != 0)
				{
					float dt = (nowMs - lastDeltaMs) / 1000.0f;
					if (dt > 0.001f)
					{
						float d = deltaBase - lastDeltaBase;
						while (d > 180.0f)
							d -= 360.0f;
						while (d < -180.0f)
							d += 360.0f;
						deltaRate = d / dt;
					}
				}
				lastDeltaBase = deltaBase;
				lastDeltaMs = nowMs;

				bool moving = (gpsSpeed > FREEZE_SPEED_KMH);
				bool steeringMoved = (fabs(deltaRate) > THAW_RATE_DPS);

				if (!moving && !steeringMoved)
				{
					if (stillStartMs == 0)
						stillStartMs = nowMs;
					if (!wasFrozen && (nowMs - stillStartMs > FREEZE_TIME_MS))
					{
						wasFrozen = true;
						frozenWAS = steerAngleActual;
						frozenDeltaBase = deltaBase;
					}
				}
				else
				{
					stillStartMs = 0;
				}

				if (wasFrozen && (moving || steeringMoved))
				{
					wasFrozen = false;
					float curDelta = yawKn_integ - yawCh_integ;
					while (curDelta > 180.0f)
						curDelta -= 360.0f;
					while (curDelta < -180.0f)
						curDelta += 360.0f;
					float shift = frozenDeltaBase - curDelta;
					while (shift > 180.0f)
						shift -= 360.0f;
					while (shift < -180.0f)
						shift += 360.0f;
					yawKn_integ += shift;
					yawCh_prev = yawCh_raw;
					yawKn_prev = yawKn_raw;
				}

				if (wasFrozen)
					steerAngleActual = frozenWAS;
			}

			// =================================================================
			// AUTO-ZERO – offset correction while driving straight
			// Uses wasOffsetF, stableStart, AUTOZERO_* from the main file
			// =================================================================
			if (gpsSpeed > AUTOZERO_SPEED_MIN)
			{
				static float azLastYaw = 0.0f;
				static uint32_t azLastTime = 0;

				float yawNow = TM1_YawDeg;
				float dYaw = yawNow - azLastYaw;
				while (dYaw > 180.0f)
					dYaw -= 360.0f;
				while (dYaw < -180.0f)
					dYaw += 360.0f;

				uint32_t now = millis();
				float dt = (now - azLastTime) / 1000.0f;
				if (dt < 0.001f)
					dt = 0.001f;
				float yawRate = fabs(dYaw) / dt;
				azLastYaw = yawNow;
				azLastTime = now;

				// Stability time interpolated from speed
				uint32_t azTimeMs;
				if (gpsSpeed <= AUTOZERO_SPEED_SLOW)
					azTimeMs = AUTOZERO_TIME_SLOW_MS;
				else if (gpsSpeed >= AUTOZERO_SPEED_FAST)
					azTimeMs = AUTOZERO_TIME_FAST_MS;
				else
				{
					float t = (gpsSpeed - AUTOZERO_SPEED_SLOW) / (AUTOZERO_SPEED_FAST - AUTOZERO_SPEED_SLOW);
					azTimeMs = (uint32_t)(AUTOZERO_TIME_SLOW_MS + t * (float)(AUTOZERO_TIME_FAST_MS - AUTOZERO_TIME_SLOW_MS));
				}

				if (yawRate < AUTOZERO_YAWRATE_MAX && fabs(steerAngleActual) < AUTOZERO_DELTA_MAX)
				{
					if (stableStart == 0)
						stableStart = now;
					if (now - stableStart > azTimeMs)
					{
						wasOffsetF += AUTOZERO_BETA * steerAngleActual;
						steerSettings.wasOffset = (int16_t)round(wasOffsetF * 100.0f);
					}
				}
				else
				{
					stableStart = 0;
				}
			}
			else
			{
				stableStart = 0;
			}
			//*****************************************************
		}
		// use Keya encoder
		if (keyaDetected && !steerConfig.SingleInputWAS && !useBNO08xRVC_WAS)
		{
			float keyaSteerAngleActual;
			static float keya_GPS_offset = 0;
			float wasDiff;

			steeringPosition = keyaSteeringPosition;
			steeringPosition = (steeringPosition + steerSettings.wasOffset);
			keyaSteerAngleActual = (float)(steeringPosition) / steerSettings.steerSensorCounts;

			if (gpsSpeed > 1.2 && !steerConfig.InvertWAS)
			{
				wasDiff = (keyaSteerAngleActual + keya_GPS_offset) - wheelAngleGPS;

				keya_GPS_offset -= (wasDiff * (0.001));
			}

			steerAngleActual = keyaSteerAngleActual + keya_GPS_offset;
			/*
			Serial.print(wasDiff);
			Serial.print(",\t");
			Serial.print(wheelAngleGPS);
			Serial.print(",\t");
			Serial.print(keyaSteerAngleActual);
			Serial.print(",\t");
			Serial.print(keya_GPS_offset);
			Serial.print(",\t");
			Serial.print(steerAngleActual);
			Serial.println(",\t");
			*/
		}
		// use ADS1115
		else if(!useBNO08xRVC_WAS)
		{
			// get steering position
			float curPos = (float)analogRead(WAS_SENSOR_PIN);
			// apparently we should be around 13610 for the old-style ADC reading at 5v, but it had an amplifier hence that 13610 target
			// Teensy ADC has no such amplifier, so let's change 3.23 to 4.35
			steeringPosition = int(curPos * 4.35);
			// Serial.println("RawPosition: " + String(curPos) + " Corrected: " + String(steeringPosition));

			// at 15cm, the raw range is closed around 3216 raw, 10100 cooked (closed) to open at 1 raw and 3 cooked
			// middle is around 1300

			// DETERMINE ACTUAL STEERING POSITION

			// convert position to steer angle. 32 counts per degree of steer pot position in my case
			//  ***** make sure that negative steer angle makes a left turn and positive value is a right turn *****
			// Approx CPD 130/ Ack 96 with LR WAS sensor  (ballpark figure)
			if (steerConfig.InvertWAS)
			{
				steeringPosition = (steeringPosition - 6805 - steerSettings.wasOffset); // 1/2 of full scale
				steerAngleActual = (float)(steeringPosition) / -steerSettings.steerSensorCounts;
			}
			else
			{
				steeringPosition = (steeringPosition - 6805 + steerSettings.wasOffset); // 1/2 of full scale
				steerAngleActual = (float)(steeringPosition) / steerSettings.steerSensorCounts;
			}
		}

		// Ackerman fix
		if (steerAngleActual < 0)
			steerAngleActual = (steerAngleActual * steerSettings.AckermanFix);

		// WAS fault or over 25km, cut steering
		if ((steerAngleActual < inputWAS[0]) || (steerAngleActual > inputWAS[20]) || gpsSpeed > 25)
		{
			steerSwitch = 1; // reset values like it turned off
			currentState = 1;
			previous = 0;
			watchdogTimer = WATCHDOG_FORCE_VALUE;
		}

		// Map WAS
		float mappedWAS = multiMap<float>(steerAngleActual, inputWAS, outputWAS, 21);
		steerAngleActual = mappedWAS;

		if (watchdogTimer < WATCHDOG_THRESHOLD)
		{
			// Enable H Bridge for IBT2, hyd aux, etc for cytron
			if (steerConfig.CytronDriver)
			{
				if (steerConfig.IsRelayActiveHigh)
				{
					digitalWrite(PWM2_RPWM, 0);
				}
				else
				{
					digitalWrite(PWM2_RPWM, 1);
				}
			}
			else
				digitalWrite(DIR1_RL_ENABLE, 1);

			steerAngleError = steerAngleActual - steerAngleSetPoint; // calculate the steering error
			// if (abs(steerAngleError)< steerSettings.lowPWM) steerAngleError = 0;

			// Don't turn wheels if speed less than 0.3km/hr
			if (gpsSpeed < 0.2)
				steerAngleError = 0;

			keyaIntendToSteer = true;
			calcSteeringPID(); // do the pid
			motorDrive();	   // out to motors the pwm value
		}
		else
		{
			// we've lost the comm to AgOpenGPS, or just stop request
			// Disable H Bridge for IBT2, hyd aux, etc for cytron
			if (steerConfig.CytronDriver)
			{
				if (steerConfig.IsRelayActiveHigh)
				{
					digitalWrite(PWM2_RPWM, 1);
				}
				else
				{
					digitalWrite(PWM2_RPWM, 0);
				}
			}
			else
				digitalWrite(DIR1_RL_ENABLE, 0); // IBT2

			keyaIntendToSteer = false;
			pwmDrive = 0; // turn off steering motor
			motorDrive(); // out to motors the pwm value
			pulseCount = 0;
		}
	} // end of timed loop

	// This runs continuously, outside of the timed loop, keeps checking for new udpData, turn sense
	// delay(1);

	// Speed pulse
	if (gpsSpeedUpdateTimer < 1000)
	{
		if (speedPulseUpdateTimer > 200) // 100 (10hz) seems to cause tone lock ups occasionally
		{
			speedPulseUpdateTimer = 0;

			// 130 pp meter, 3.6 kmh = 1 m/sec = 130hz or gpsSpeed * 130/3.6 or gpsSpeed * 36.1111
			// gpsSpeed = ((float)(autoSteerUdpData[5] | autoSteerUdpData[6] << 8)) * 0.1;
			float speedPulse = gpsSpeed * 36.1111;

			// Serial.print(gpsSpeed); Serial.print(" -> "); Serial.println(speedPulse);

			if (gpsSpeed > 0.11)
			{ // 0.10 wasn't high enough
				tone(velocityPWM_Pin, uint16_t(speedPulse));
			}
			else
			{
				noTone(velocityPWM_Pin);
			}
		}
	}
	else // if gpsSpeedUpdateTimer hasn't update for 1000 ms, turn off speed pulse
	{
		noTone(velocityPWM_Pin);
	}

} // end of main loop

// UDP Receive
void ReceiveUdp()
{
	uint16_t len = Eth_udpAutoSteer.parsePacket();

	// if (len > 0)
	// {
	//  Serial.print("ReceiveUdp: ");
	//  Serial.println(len);
	// }

	// Check for len > 4, because we check byte 0, 1, 3 and 3
	if (len > 4)
	{
		Eth_udpAutoSteer.read(autoSteerUdpData, UDP_TX_PACKET_MAX_SIZE);

		if (autoSteerUdpData[0] == 0x80 && autoSteerUdpData[1] == 0x81 && autoSteerUdpData[2] == 0x7F) // Data
		{
			if (autoSteerUdpData[3] == 0xFE && Autosteer_running) // 254
			{
				gpsSpeed = ((float)(autoSteerUdpData[5] | autoSteerUdpData[6] << 8)) * 0.1;
				gpsSpeedUpdateTimer = 0;

				prevGuidanceStatus = guidanceStatus;

				guidanceStatus = autoSteerUdpData[7];
				guidanceStatusChanged = (guidanceStatus != prevGuidanceStatus);

				// Bit 8,9    set point steer angle * 100 is sent
				steerAngleSetPoint = ((float)(autoSteerUdpData[8] | ((int8_t)autoSteerUdpData[9]) << 8)) * 0.01; // high low bytes

				// Serial.print("steerAngleSetPoint: ");
				// Serial.println(steerAngleSetPoint);

				// Serial.println(gpsSpeed);

				if ((bitRead(guidanceStatus, 0) == 0) /* || (gpsSpeed < 0.1)*/ || (steerSwitch == 1))
				{
					watchdogTimer = WATCHDOG_FORCE_VALUE; // turn off steering motor
				}
				else // valid conditions to turn on autosteer
				{
					watchdogTimer = 0; // reset watchdog
				}

				// Bit 10 Tram
				tram = autoSteerUdpData[10];

				// Bit 11
				relay = autoSteerUdpData[11];

				// Bit 12
				relayHi = autoSteerUdpData[12];

				//----------------------------------------------------------------------------
				// Serial Send to agopenGPS

				int16_t sa = (int16_t)(steerAngleActual * 100);

				PGN_253[5] = (uint8_t)sa;
				PGN_253[6] = sa >> 8;

				// heading
				PGN_253[7] = (uint8_t)9999;
				PGN_253[8] = 9999 >> 8;

				// roll
				PGN_253[9] = (uint8_t)8888;
				PGN_253[10] = 8888 >> 8;

				PGN_253[11] = switchByte;
				PGN_253[12] = (uint8_t)pwmDisplay;

				// checksum
				int16_t CK_A = 0;
				for (uint8_t i = 2; i < PGN_253_Size; i++)
					CK_A = (CK_A + PGN_253[i]);

				PGN_253[PGN_253_Size] = CK_A;

				// off to AOG
				SendUdp(PGN_253, sizeof(PGN_253), Eth_ipDestination, portDestination);

				// Steer Data 2 -------------------------------------------------
				if (steerConfig.PressureSensor || steerConfig.CurrentSensor)
				{
					if (aog2Count++ > 2)
					{
						// Send fromAutosteer2
						PGN_250[5] = (byte)sensorReading;

						// add the checksum for AOG2
						CK_A = 0;

						for (uint8_t i = 2; i < PGN_250_Size; i++)
						{
							CK_A = (CK_A + PGN_250[i]);
						}

						PGN_250[PGN_250_Size] = CK_A;

						// off to AOG
						SendUdp(PGN_250, sizeof(PGN_250), Eth_ipDestination, portDestination);
						aog2Count = 0;
					}
				}

				// Serial.println(steerAngleActual);
				//--------------------------------------------------------------------------
			}

			// steer settings
			else if (autoSteerUdpData[3] == 0xFC && Autosteer_running) // 252
			{
				// PID values
				steerSettings.Kp = ((float)autoSteerUdpData[5]); // read Kp from AgOpenGPS

				steerSettings.highPWM = autoSteerUdpData[6]; // read high pwm

				steerSettings.lowPWM = (float)autoSteerUdpData[7]; // read lowPWM from AgOpenGPS

				steerSettings.minPWM = autoSteerUdpData[8]; // read the minimum amount of PWM for instant on

				float temp = (float)steerSettings.minPWM * 1.2;
				steerSettings.lowPWM = (byte)temp;

				steerSettings.steerSensorCounts = autoSteerUdpData[9]; // sent as setting displayed in AOG

				steerSettings.wasOffset = (autoSteerUdpData[10]); // read was zero offset Lo

				steerSettings.wasOffset |= (autoSteerUdpData[11] << 8); // read was zero offset Hi

				steerSettings.AckermanFix = (float)autoSteerUdpData[12] * 0.01;

				// crc
				// autoSteerUdpData[13];

				// store in EEPROM
				EEPROM.put(10, steerSettings);

				// Re-Init steer settings
				steerSettingsInit();
			}

			else if (autoSteerUdpData[3] == 0xFB) // 251 FB - SteerConfig
			{
				uint8_t sett = autoSteerUdpData[5]; // setting0

				if (bitRead(sett, 0))
					steerConfig.InvertWAS = 1;
				else
					steerConfig.InvertWAS = 0;
				if (bitRead(sett, 1))
					steerConfig.IsRelayActiveHigh = 1;
				else
					steerConfig.IsRelayActiveHigh = 0;
				if (bitRead(sett, 2))
					steerConfig.MotorDriveDirection = 1;
				else
					steerConfig.MotorDriveDirection = 0;
				if (bitRead(sett, 3))
					steerConfig.SingleInputWAS = 1;
				else
					steerConfig.SingleInputWAS = 0;
				if (bitRead(sett, 4))
					steerConfig.CytronDriver = 1;
				else
					steerConfig.CytronDriver = 0;
				if (bitRead(sett, 5))
					steerConfig.SteerSwitch = 1;
				else
					steerConfig.SteerSwitch = 0;
				if (bitRead(sett, 6))
					steerConfig.SteerButton = 1;
				else
					steerConfig.SteerButton = 0;
				if (bitRead(sett, 7))
					steerConfig.ShaftEncoder = 1;
				else
					steerConfig.ShaftEncoder = 0;

				steerConfig.PulseCountMax = autoSteerUdpData[6];

				// was speed
				// autoSteerUdpData[7];

				sett = autoSteerUdpData[8]; // setting1 - Danfoss valve etc

				if (bitRead(sett, 0))
					steerConfig.IsDanfoss = 1;
				else
					steerConfig.IsDanfoss = 0;
				if (bitRead(sett, 1))
					steerConfig.PressureSensor = 1;
				else
					steerConfig.PressureSensor = 0;
				if (bitRead(sett, 2))
					steerConfig.CurrentSensor = 1;
				else
					steerConfig.CurrentSensor = 0;
				if (bitRead(sett, 3))
					steerConfig.IsUseY_Axis = 1;
				else
					steerConfig.IsUseY_Axis = 0;

				// crc
				// autoSteerUdpData[13];

				EEPROM.put(40, steerConfig);

				// Re-Init
				steerConfigInit();

			} // end FB
			else if (autoSteerUdpData[3] == 200) // Hello from AgIO
			{
				if (Autosteer_running)
				{
					int16_t sa = (int16_t)(steerAngleActual * 100);

					helloFromAutoSteer[5] = (uint8_t)sa;
					helloFromAutoSteer[6] = sa >> 8;

					helloFromAutoSteer[7] = (uint8_t)helloSteerPosition;
					helloFromAutoSteer[8] = helloSteerPosition >> 8;
					helloFromAutoSteer[9] = switchByte;

					SendUdp(helloFromAutoSteer, sizeof(helloFromAutoSteer), Eth_ipDestination, portDestination);
				}
				if (useBNO08xI2C || useTM171)
				{
					SendUdp(helloFromIMU, sizeof(helloFromIMU), Eth_ipDestination, portDestination);
				}
			}

			else if (autoSteerUdpData[3] == 201)
			{
				// make really sure this is the subnet pgn
				if (autoSteerUdpData[4] == 5 && autoSteerUdpData[5] == 201 && autoSteerUdpData[6] == 201)
				{
					networkAddress.ipOne = autoSteerUdpData[7];
					networkAddress.ipTwo = autoSteerUdpData[8];
					networkAddress.ipThree = autoSteerUdpData[9];

					// save in EEPROM and restart
					EEPROM.put(60, networkAddress);
					SCB_AIRCR = 0x05FA0004; // Teensy Reset
				}
			} // end 201

			// whoami
			else if (autoSteerUdpData[3] == 202)
			{
				// make really sure this is the reply pgn
				if (autoSteerUdpData[4] == 3 && autoSteerUdpData[5] == 202 && autoSteerUdpData[6] == 202)
				{
					IPAddress rem_ip = Eth_udpAutoSteer.remoteIP();

					// hello from AgIO
					uint8_t scanReply[] = {128, 129, Eth_myip[3], 203, 7,
										   Eth_myip[0], Eth_myip[1], Eth_myip[2], Eth_myip[3],
										   rem_ip[0], rem_ip[1], rem_ip[2], 23};

					// checksum
					int16_t CK_A = 0;
					for (uint8_t i = 2; i < sizeof(scanReply) - 1; i++)
					{
						CK_A = (CK_A + scanReply[i]);
					}
					scanReply[sizeof(scanReply) - 1] = CK_A;

					static uint8_t ipDest[] = {255, 255, 255, 255};
					uint16_t portDest = 9999; // AOG port that listens

					// off to AOG
					SendUdp(scanReply, sizeof(scanReply), ipDest, portDest);
				}
			}
		} // end if 80 81 7F
	}
}

#ifdef ARDUINO_TEENSY41
void SendUdp(uint8_t *data, uint8_t datalen, IPAddress dip, uint16_t dport)
{
	Eth_udpAutoSteer.beginPacket(dip, dport);
	Eth_udpAutoSteer.write(data, datalen);
	Eth_udpAutoSteer.endPacket();
}
#endif

// Rob Tillaart, https://github.com/RobTillaart/MultiMap
template <typename T>
T multiMap(T value, T *_in, T *_out, uint8_t size)
{
	// take care the value is within range
	// value = constrain(value, _in[0], _in[size-1]);
	if (value <= _in[0])
		return _out[0];
	if (value >= _in[size - 1])
		return _out[size - 1];

	// search right interval
	uint8_t pos = 1; // _in[0] already tested
	while (value > _in[pos])
		pos++;

	// this will handle all exact "points" in the _in array
	if (value == _in[pos])
		return _out[pos];

	// interpolate in the right segment for the rest
	return (value - _in[pos - 1]) * (_out[pos] - _out[pos - 1]) / (_in[pos] - _in[pos - 1]) + _out[pos - 1];
}
