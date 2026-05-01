/*
 * UDP Autosteer code for Teensy 4.1
 * For Andy's Keya/CANBUS board
 * Nov 2025
 * Like all Arduino code - copied from somewhere else :)
 * So don't claim it as your own
 */

// Serial Ports
#define SerialAOG Serial			  // AgIO USB conection
HardwareSerial *SerialGPS = &Serial3; // Main postion receiver (GGA)
HardwareSerial *SerialIMU = &Serial5; // IMU

constexpr int serial_buffer_size = 1023;

const int32_t baudGPS = 460800;
const int32_t baudRTK = 115200; // most are using Xbee radios with default of 115200

#define ImuWire Wire // SCL=19:A5 SDA=18:A4
#define RAD_TO_DEG_X_10 572.95779513082320876798154814105

// Status LED's
//
#define TeensyLED 13
// Apart from that work it out yourself :D
/*****************************************************************/

#include "zNMEAParser.h"
#include <Wire.h>
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>
#include <FlexCAN_T4.h>
#include "BNO_RVC.h"

elapsedMillis bnoTimer;
bool bnoTrigger = false;

// I2C BNO085
#define i2cBNO_REPORT_INTERVAL 20
elapsedMillis i2cBNOTimer = 0;
#include "BNO08x_AOG.h"
bool useBNO08xI2C = false;

// BNO08x address variables to check where it is
const uint8_t bno08xAddresses[] = {0x4A, 0x4B};
const int16_t nrBNO08xAdresses = sizeof(bno08xAddresses) / sizeof(bno08xAddresses[0]);
uint8_t bno08xAddress;
BNO080 bno08x;

// Keya Support
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_256> canbus1;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_256> canbus2;
FlexCAN_T4<CAN3, RX_SIZE_256, TX_SIZE_256> canbus3;

elapsedMillis lastKeyaHeatbeat;
bool keyaDetected = false;
bool keyaIntendToSteer;
int16_t keyaSteeringPosition;
int16_t keyaCurrentSetSpeed;
int16_t keyaCurrentActualSpeed;

#define wheelBase 3.20
int8_t workingDir;
float wheelAngleGPS;

struct ConfigIP
{
	uint8_t ipOne = 192;
	uint8_t ipTwo = 168;
	uint8_t ipThree = 5;
};
ConfigIP networkAddress; // 3 bytes

// IP & MAC address of this module of this module
byte Eth_myip[4] = {0, 0, 0, 0}; // This is now set via AgIO
byte mac[] = {0x00, 0x00, 0x56, 0x00, 0x00, 0x78};

unsigned int portMy = 5120;						 // port of this module
unsigned int AOGNtripPort = 2233;				 // port NTRIP data from AOG comes in
unsigned int AOGAutoSteerPort = 8888;			 // port Autosteer data from AOG comes in
unsigned int portDestination = 9999;			 // Port of AOG that listens
char Eth_NTRIP_packetBuffer[serial_buffer_size]; // buffer for receiving ntrip data

// An EthernetUDP instance to let us send and receive packets over UDP
EthernetUDP Eth_udpPAOGI;	  // Out port 5544
EthernetUDP Eth_udpNtrip;	  // In port 2233
EthernetUDP Eth_udpAutoSteer; // In & Out Port 8888

IPAddress Eth_ipDestination;

byte CK_A = 0;
byte CK_B = 0;
int relposnedByteCount = 0;

// Speed pulse output
elapsedMillis speedPulseUpdateTimer = 0;
byte velocityPWM_Pin = 36; // Velocity (MPH speed) PWM pin

// Used to set CPU speed
extern "C" uint32_t set_arm_clock(uint32_t frequency); // required prototype

bool useDual = false;
bool dualReadyGGA = false;
bool dualReadyRelPos = false;

elapsedMillis GGAReadyTime = 10000;
elapsedMillis ethernetLinkCheck = 1000;

// Dual
double headingcorr = 900; // 90deg heading correction (90deg*10)

double baseline = 0;
double rollDual = 0;
double relPosD = 0;
double heading = 0;
double headingVTG = 0;
double headingRate = 0;
int8_t GPS_Hz = 10;
int solQualityHPR;

byte ackPacket[72] = {0xB5, 0x62, 0x01, 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

uint8_t GPSrxbuffer[serial_buffer_size]; // Extra serial rx buffer
uint8_t GPStxbuffer[serial_buffer_size]; // Extra serial tx buffer
uint8_t RTKrxbuffer[serial_buffer_size]; // Extra serial rx buffer

/* A parser is declared with 3 handlers at most */
NMEAParser<3> parser;

bool isTriggered = false;
bool blink = false;

bool Autosteer_running = true; // Auto set off in autosteer setup

float roll = 0;
float pitch = 0;
float yaw = 0;

const uint8_t WAS_SENSOR_PIN = A15;

// TM171 stuff
#include "RunningAverage.h"
RunningAverage myRA(7);
int samples = 0;
float avg = 0;
elapsedMillis TM171lastData;
elapsedMillis imuTimer;
bool imuTrigger = false;
bool useTM171 = false;

// ******************************* BNO WAS SENSOR *******************************
// BNO as WAS sensor
HardwareSerial *SerialIMU_WAS = &Serial6; // IMU for WAS sensor (if used)
BNO_rvc rvcWAS;							  				// knuckle RVC
BNO_rvcData bnoDataWAS{};						  // knuckle data
bool useBNO08xRVC_WAS = false;			  // knuckle RVC detected
extern volatile float TM1_YawDeg;		  // TM171 Yaw in degrees, updated in imuHandler()
// --- Auto-zero parameters (from BNO-WAS version) ---
static float wasOffsetF = 0.0f; // offset as float (deg)
static uint32_t stableStart = 0;

static const float AUTOZERO_SPEED_MIN = 1.0f;	// [km/h]
static const float AUTOZERO_YAWRATE_MAX = 0.8f; // [°/s]
static const float AUTOZERO_DELTA_MAX = 20.0f;	// [°]
static const uint32_t AUTOZERO_TIME_MS = 300;	// [ms]   (set higher for large stable vehicles and lower for small bouncy ones, range: 200-600)

static const float AUTOZERO_BETA = 0.05f; // offset correction (sets the step size, i.e. how fast WAS moves toward 0)

// ******************************* BNO WAS SENSOR *******************************

// Setup procedure ------------------------
void setup()
{
	delay(500);				  // Small delay so serial can monitor start up
	set_arm_clock(450000000); // Set CPU speed to 150mhz
	Serial.begin(115200);
	Serial.println("\r\n** Andy's board (Inc Keya CANBUS, TM171 & HPR Dual) **\r\n");
	Serial.print("CPU speed set to: ");
	Serial.println(F_CPU_ACTUAL);
	pinMode(TeensyLED, OUTPUT);

	// the dash means wildcard
	parser.setErrorHandler(errorHandler);
	parser.addHandler("G-GGA", GGA_Handler);
	parser.addHandler("G-VTG", VTG_Handler);
	parser.addHandler("G-HPR", HPR_Handler);

	delay(10);
	Serial.println("Start setup");

	SerialGPS->begin(baudGPS);
	SerialGPS->addMemoryForRead(GPSrxbuffer, serial_buffer_size);
	SerialGPS->addMemoryForWrite(GPStxbuffer, serial_buffer_size);

	delay(10);
	SerialIMU->begin(115200);

	Serial.println("SerialAOG, SerialIMU, and SerialGPS initialized");

	Serial.println("\r\nChecking for BNO085 RVC WAS");
	SerialIMU_WAS->begin(115200);
	rvcWAS.begin(SerialIMU_WAS);
	static elapsedMillis rvcWasTimeout = 0;
	while (rvcWasTimeout < 1000)
	{
		if (rvcWAS.read(&bnoDataWAS))
		{
			useBNO08xRVC_WAS = true;
			Serial.println("BNO085 RVC WAS detected!!");
			break;
		}
	}
	if (!useBNO08xRVC_WAS)
	{
		Serial.println("No BNO085 RVC WAS detected, will use ADS1115 for WAS");
	}
	Serial.println("\r\nStarting AutoSteer...");
	autosteerSetup();

	Serial.println("\r\nStarting Ethernet...");
	EthernetStart();

	Serial.println("\r\nStarting CANBUS...");
	CAN_Setup();

	Serial.println("Checking for i2c BNO08x");

	ImuWire.begin();

	uint8_t error;

	for (int16_t i = 0; i < nrBNO08xAdresses; i++)
	{
		bno08xAddress = bno08xAddresses[i];

		ImuWire.beginTransmission(bno08xAddress);
		error = ImuWire.endTransmission();

		if (error == 0)
		{
			// Serial.println("Error = 0");
			Serial.print("0x");
			Serial.print(bno08xAddress, HEX);
			Serial.println(" BNO08X Ok.");

			// Initialize BNO080 lib
			if (bno08x.begin(bno08xAddress, ImuWire)) //??? Passing NULL to non pointer argument, remove maybe ???
			{
				// Increase I2C data rate to 400kHz
				ImuWire.setClock(400000);

				delay(300);

				bno08x.enableGameRotationVector(i2cBNO_REPORT_INTERVAL);
				i2cBNOTimer = 0;
				useBNO08xI2C = true;
			}
			else
			{
				Serial.println("BNO080 not detected at given I2C address.");
			}
		}
		else
		{
			// Serial.println("Error = 4");
			Serial.print("0x");
			Serial.print(bno08xAddress, HEX);
			Serial.println(" BNO08X not Connected or Found");
		}
		if (useBNO08xI2C)
			break;
	}

	TM171setup();
	delay(200);
	TM171process();

	if (TM171lastData <= 80)
	{
		Serial.println("Received data from TM171");
		useTM171 = true;
		imuHandler();
	}
	else
	{
		Serial.println("No fresh data from TM171");
	}
	if (!useTM171 && !useBNO08xI2C)
	{
		Serial.println("****** No IMU detected!!! ******");
	}

	/// ******************************
	/// WAS ADC CONTROL
	Serial.println("Setting up WAS ADC");
	analogReadResolution(12);
	analogReadAveraging(16);
	pinMode(WAS_SENSOR_PIN, INPUT_DISABLE);
	/// ******************************

	Serial.println("\r\nEnd setup, waiting for GPS...\r\n");
}

void loop()
{
	// Read incoming nmea from GPS
	if (SerialGPS->available())
	{
		parser << SerialGPS->read();
	}

	// Check for RTK via UDP
	unsigned int packetLength = Eth_udpNtrip.parsePacket();
	if (packetLength > 0)
	{
		if (packetLength > serial_buffer_size)
			packetLength = serial_buffer_size;
		Eth_udpNtrip.read(Eth_NTRIP_packetBuffer, packetLength);
		SerialGPS->write(Eth_NTRIP_packetBuffer, packetLength);
	}

	// If both dual messages are ready, send to AgOpen
	if (dualReadyGGA == true && dualReadyRelPos == true)
	{
		BuildNmea();
		dualReadyGGA = false;
		dualReadyRelPos = false;
	}

	// Check the message when the buffer is full
	if (relposnedByteCount > 71)
	{
		if (calcChecksum())
		{
			// if(deBug) Serial.println("RelPos Message Recived");
			useDual = true;
			relPosDecode();
		}
		relposnedByteCount = 0;
	}

	TM171process();
	if (useTM171 && imuTimer > 70 && imuTrigger)
	{
		imuTrigger = false;
		imuHandler();
	}
	else if (useBNO08xI2C && i2cBNOTimer > 20)
	{
		readBNO();
	}
	if (rvcWAS.read(&bnoDataWAS))
	{
		//Serial.println("read! " + String(bnoDataWAS.yawX10 / 10.0f));
		useBNO08xRVC_WAS = true;
	}

	if (Autosteer_running)
		autosteerLoop();
	else
		ReceiveUdp();

	// GGA timeout, turn off GPS LED's etc
	if (GGAReadyTime > 10000) // GGA age over 10sec
	{
		useDual = false;
	}

	if (ethernetLinkCheck > 10000)
	{
		if (Ethernet.linkStatus() == LinkON)
		{
			ethernetLinkCheck = 0;
		}
	}

} // End Loop
//**************************************************************************

bool calcChecksum()
{
	CK_A = 0;
	CK_B = 0;

	for (int i = 2; i < 70; i++)
	{
		CK_A = CK_A + ackPacket[i];
		CK_B = CK_B + CK_A;
	}

	return (CK_A == ackPacket[70] && CK_B == ackPacket[71]);
}
