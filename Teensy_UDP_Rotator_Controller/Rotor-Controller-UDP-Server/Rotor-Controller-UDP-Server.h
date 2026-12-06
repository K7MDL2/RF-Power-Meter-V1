/*
 Rotor-Controller-UDP-Server:
 This sketch receives UDP message commands from a client to turn a rotator and sends rotator position
 information back to the client.

January 2021
K7MDL

 This code is in the public domain.
 */

#include <Arduino.h>
#include <QNEthernet.h>
using namespace qindesign::network;
#include <EEPROM.h>
#include "RotorSpeedControl.h"
#include "RotorRotctld.h"
#include "RotorWebUi.h"
#include "RotorWebServer.h"
#include "RotorSerialProto.h"
#include <RFPM_FeatureConfig.h>
// 
//____________________________________ Defines _________________________________________________
//
#define LED 13
#define ROTOR_AC_POWER_PIN 28
#define LEFT_FAST_PIN 29
#define LEFT_SLOW_PIN 30
#define RIGHT_FAST_PIN 31
#define RIGHT_SLOW_PIN 32
#define ROTOR_ANALOG_AZ_PIN A0
#define BUFFER_SIZE  (512)
#define LINE_STR_LENGTH         (20u)
#define BUF_LEN  BUFFER_SIZE
#define ON 1
#define OFF 0
#define STOP 0
#define CW 1
#define CCW 2
// 
//____________________________________ IP Settings _________________________________________________
//
// Enter a MAC address and IP address for your controller below. MAC not required for Teensy cause we are using TeensyMAC function.
// The IP address will be dependent on your local network:  don't need this since we can automatically figure ou tthe mac
//byte mac[] = {
//  0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xEC
//};
// The rotator obtains its address by DHCP. Reserve its address (192.168.2.189 in the
// desktop apps) against the MAC printed on the serial console at startup.
unsigned int localPort = 7946;     // local port to LISTEN for the remote display/Desktop app
//unsigned int localPort_Nex = 7945;     // local port to LISTEN for the remote display/Desktop app

// buffers for receiving and sending data
char packetBuffer[BUFFER_SIZE];  // buffer to hold incoming packet,
char ReplyBuffer[] = "Random Reply";        // a string to send back

IPAddress enet_caller_ip;
uint16_t enet_caller_port = 0;
bool enet_caller_known = false;
unsigned long enet_caller_last_seen = 0;
const unsigned long ENET_CALLER_TIMEOUT_MS = 10000;

// An EthernetUDP instance to let us send and receive packets over UDP
EthernetUDP Udp;

// Hamlib rotctld TCP server (configurable port, default 4533)
#define ROTCTLD_PORT 4533
EthernetServer rotctld_server;
bool rotctld_started = false;
uint16_t rotctld_active_port = 0;

// HTTP status & control web server (port 80)
#define WEB_SERVER_PORT 80
EthernetServer web_server(WEB_SERVER_PORT);
bool web_server_started = false;

// Runtime feature flags, ports, and Web Basic Auth credentials (EEPROM offset 2048)
RFPM_FeatureConfig::Data rotor_features;

// Dual-protocol serial interface (Yaesu GS232 + EasyComm II) on Teensy Triple Serial CDC #2
#define ROTOR_PROTO_SERIAL SerialUSB1
unsigned long serial_proto_last_cmd_ms = 0;
bool serial_proto_active = false;
// 
//____________________________________ Variables _________________________________________________
//
float ADC_COUNTS=1024;
float Vref = 3.3f;        // 3.3VDC for Nano and ESP32 (M5stack uses ESP32)  ESP32 also has calibrated Vref curve
uint8_t METERID = 100;    // tracks current Meter ID number Resets to default_METERID.
uint8_t rx_buffer[BUFFER_SIZE];
uint8_t tx_buffer[BUFFER_SIZE];
uint8_t rx_count = 0;
uint8_t tx_count = 0;
uint8_t sdata[BUFFER_SIZE], *pSdata=sdata, *pSdata1=sdata, *pSdata2=sdata;
uint8_t enet_ready = 0;
uint8_t enet_stack_started = 0;   // FNET stack initialized; DHCP then runs in the background
unsigned long enet_poll_time = 0;
uint8_t DBG = 0;
uint16_t RotorTargetAZ;
float RotorAZ;
int16_t RotorAZ_Offset = 0; //-130;  // If the antenna is offset from rotator alignment 
float Preset[10] = {0.0, 30.0, 62.0, 91.0, 144.0, 169.0, 261.0, 279.0, 0.0};  //(desktop app uses 1-8, skips 0 and 9 slots)
uint16_t RotorAZ_StartPos = 1; //302;   //North is center of 360 swing.  This offsets to 180 for south stopping rotator.
float RotorAZ_raw;
uint8_t Rotor_StopBand = 2;
uint16_t manual_limit_CCW = 1;
uint16_t manual_limit_CW = 359;
float RotorPosV;
uint16_t RotorPosCounts;
uint16_t RotorPosCounts_raw;
uint8_t SlowdownDegrees = 6;
uint8_t MoveRotor = STOP;
bool RotorHasDestination = false;
RotorSpeedControl rotor_speed;
uint8_t last_motion_state = 0;   // dedupes Moving FAST/SLOW status messages; reset in allOff()
unsigned long relay_settle_time = 0;        // set by allOff(); motion relays stay out until settled
#define RELAY_SETTLE_MS 250                 // break-before-make deadtime after any allOff()
uint8_t MovetoPreset = 0;
unsigned long stall_detect_timer = 0;
uint8_t STALL_DETECT_DISTANCE = 4;  // number of degrees rotor needs to move to reset timeout timer
uint16_t STALL_TIMEOUT = 4000;  // number in milliseconds
float RotorAZ_raw_last = 0.0f;
bool rotor_stalled = false;
uint8_t rotor_bump_dir = STOP;
unsigned long rotor_bump_until_ms = 0;
uint16_t map_pos_low_Counts = 245;  // A 33 ohm resistor is between the pot and ground and also the pot and 3.3V.  
                                    //There is a 1.756V range in the middle with 0.756 to ground on the bottom of the pot
                                    // and 2.52V on the top of the pot as measured in my install with HD-73 rotor with 75ohm pot.
                                    // Adjust to 180 on the West Side of rotation (CCW).
uint16_t map_pos_high_Counts = 775; //782;  // Adjust these number for actual install.  A map function wil expand this to 1024 count range 
                                      // as if the pot was swinging a full 0 to 3.3V.
                                      // Adjust to 180 on the east side of rotation (CW).
unsigned long timer;   // For watchdog timer on Teensy
