/*
 Rotor-Controller-UDP-Server:
 This sketch receives UDP message commands from a client to turn a rotator and sends rotator position
 information back to the client.

 Program consists of 3 parts - this file, Rotor-Controller-UDP-Server-Enet.ino, and Rotor-Controller-UDP-Server-RotorHandler.ino

January 2021
Updated : August 6, 2023 
K7MDL

 This code is in the public domain.
 */


// This is a test program to send and receive data with the the K7MDL RF Wattmeter and Band Decoder
// Use with UDP-CPU-1 program.  Set up your IP addresses to your network.
// Jan 1, 2021

#include <Arduino.h>
#include <NativeEthernet.h>
#include <NativeEthernetUdp.h>
#include "Rotor-Controller-UDP-Server.h"
#include <avr/wdt.h>
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
#include <LittleFS.h>
#include <RFPM_Recovery.h>
#include <RFPM_RecoveryStorage.h>
#include <RFPM_RestoreValidation.h>
#include <RFPM_RecoveryStatus.h>

static RFPM_RecoveryStorage rotor_recovery_storage;
// Future restore code must clear this before beginning a journal transition.
static bool rotor_recovery_ready = false;
static RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;

bool rotor_recovery_image_valid()
{
  constexpr size_t image_size = 18;
  if (sizeof(map_pos_low_Counts) != 2 || sizeof(map_pos_high_Counts) != 2 ||
      sizeof(manual_limit_CW) != 2 || sizeof(manual_limit_CCW) != 2 ||
      sizeof(RotorAZ_StartPos) != 2 || sizeof(STALL_DETECT_DISTANCE) != 1 ||
      sizeof(STALL_TIMEOUT) != 2 || sizeof(Rotor_StopBand) != 1 ||
      sizeof(RotorAZ_Offset) != 2 || EEPROM.length() < image_size) return false;
  uint8_t image[image_size];
  for (size_t i = 0; i < image_size; ++i) image[i] = EEPROM.read(i);
  return RFPM_RestoreValidation::rotator_v1(image, image_size).issue ==
         RFPM_RestoreValidation::Issue::None;
}
#endif

bool rotor_motion_allowed()
{
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
  return rotor_recovery_ready;
#else
  return true;
#endif
}

//void(* resetFunc) (void) = 0;   // set up software reset function - causes a hang on Teensy 4.1
// 
//____________________________________ SETUP _________________________________________________
//
void setup()
{
  DBG = 0;
  // set pinMode here to prevent all relays from turning on at once.
  set_pins();
  // Open serial communications and wait for port to open:
  Serial.begin(115200);
  analogReadResolution(10);   // position math expects 0-1023 counts
  analogReadAveraging(32);    // hardware-average each analogRead for a quieter position reading
  digitalWrite(LED, OFF);
  // set pinMode here to prevent all relays from turning on at once.
  send_pin_Status();
  init_relay_state();
  enet_start();

#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
  rotor_recovery_ready = false;
  rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
  const auto mount = rotor_recovery_storage.mount();
  if (mount == RFPM_RecoveryStorage::MountResult::Blank)
      rotor_recovery_status = RFPM_RecoveryStatus::State::Blank;
  else if (mount == RFPM_RecoveryStorage::MountResult::Mounted)
  {
      RFPM_Recovery journal(*rotor_recovery_storage.filesystem(), RFPM_Recovery::Device::RotatorV1);
      switch (journal.state()) {
          case RFPM_Recovery::State::Unprovisioned:
              rotor_recovery_status = RFPM_RecoveryStatus::State::Unprovisioned;
              break;
          case RFPM_Recovery::State::Pending:
              rotor_recovery_status = RFPM_RecoveryStatus::State::Pending;
              break;
          case RFPM_Recovery::State::Error:
              rotor_recovery_status = RFPM_RecoveryStatus::State::Error;
              break;
          case RFPM_Recovery::State::Ready:
              rotor_recovery_ready = rotor_recovery_image_valid();
              rotor_recovery_status = rotor_recovery_ready ? RFPM_RecoveryStatus::State::Ready :
                                                             RFPM_RecoveryStatus::State::InvalidImage;
              break;
      }
  }
  if (rotor_recovery_ready)
  {
      get_EE_Vars();
      Serial.println("RTR1-Recovery journal ready; EEPROM loaded");
  }
  else
      Serial.println("RTR1-ERROR - Recovery interlock active; outputs inhibited and EEPROM untouched");
#else
  //if (1)    // force EEPROM rewrite to defaults
  if (EEPROM.read(0) != 'G') 
  {
      Serial.print("RTR1-Initializing EEPROM to default values - Byte 0 = ");
      Serial.println(EEPROM.read(0));
      set_EE_Vars();  // 'G' is good EEPROM otherwise reset EEPROM values to default
      EEPROM.update(0,'G');  // mark EEPROM as programmed
  }   
  else 
  {
      get_EE_Vars();   // found a 'G' in byte 0, read it, esle skip and use the defaults in memory.
      Serial.println("RTR1-EEPROM Read completed");
  }
#endif
  
  //load_presets();  can use this function if desired.  When commented out, uses the values initialized in the .h file
      
  /*    Available time periods:      
      ATMega 8, 168, 328, 1280, 2560:
      WDTO_15MS (15 ms )
      WDTO_30MS (30 ms)
      WDTO_60MS (60 ms)
      WDTO_120MS (120 ms)
      WDTO_250MS (250 ms)
      WDTO_500MS (500 ms)
      WDTO_1S (1 sec)
      WDTO_2S (2 sec)
  */    
  //wdt_enable(WDTO_2S);  // (30 ms)   // does not seem to work on the Teensy 4.1.
  //  Serial.println("RTR1-Enabled Watchdog Timer");
    
    Serial.println("RTR1-Completed Setup()");
}
// 
//____________________________________ LOOP _________________________________________________
//
void loop()
{
    static unsigned long rotor_state_time;
  
    timer = millis() + 10000UL;                                 // length of time we will reset WDT
    
    if (!enet_ready){
        if ((millis() - enet_poll_time) > 1000)
        {
            // Cheap non-blocking checks only: rotor control and stall detection must never wait on networking.
            enet_poll_time = millis();
            if (!enet_stack_started)
                enet_start();
            else
            {
                IPAddress dhcp_ip = Ethernet.localIP();   // background DHCP has an address once nonzero
                if ((uint32_t)dhcp_ip != 0)
                {
                    char dbg_buf[48];
                    snprintf(dbg_buf, sizeof(dbg_buf), "RTR1-Ethernet DHCP address = %u.%u.%u.%u", dhcp_ip[0], dhcp_ip[1], dhcp_ip[2], dhcp_ip[3]);
                    Serial.println(dbg_buf);
                    if (Udp.begin(localPort))
                        enet_ready = 1;
                    else
                        Serial.println("RTR1-Ethernet UDP listen failed; will retry.");
                }
            }
        }
    }
    enet_read();   // sets rx_count if there is data
    if (rx_count!=0)
      get_remote_cmd();       // scan buffer for command strings
    
    #ifdef STRESS_TEST_RELAYS
        stress_test_relays();
    #endif
  
    // Run the rotor control tick faster while moving for finer slowdown/stop precision
    // and quicker stall detection. Idle tick stays at 200ms.
    if ((millis() - rotor_state_time) > (unsigned long)((MoveRotor || MovetoPreset) ? 50 : 200))
    {
        rotor_state_time = millis();
        if (!rotor_motion_allowed())
        {
            if (MoveRotor || MovetoPreset)
                allOff();
            MoveRotor = STOP;
            MovetoPreset = OFF;
            RotorTargetAZ = 0;
            return;
        }
        Rotor_state();   // reads the positions updating sposition variables
        stall_detect();   // check for stall during movement and stop with error msg if timeout exceeded      
        compute_rotor_move();  // mnually or auto move rotor
        if (!MovetoPreset && !MoveRotor)
              RotorTargetAZ = 0;
        if (DBG==1) Serial.print("RTR1-Rotor AZ = ");
        if (DBG==1) Serial.print(RotorAZ);
        if (DBG==1) Serial.print(" Target AZ = ");
        if (RotorTargetAZ > 360){if (DBG==1) Serial.print(RotorTargetAZ-360);}
        else {if (DBG==1) Serial.println(RotorTargetAZ);}
    }
    //wdt_reset();
}
// 
//____________________________________ rotor_position_counts _________________________________________________
//
// read the ADC voltage and store counts returned in global var
void rotor_position_counts(void)
{
    // Denoise the position pot reading without blocking the 200ms control tick:
    // each analogRead is hardware-averaged (32x, set in setup) and the median of
    // 5 readings rejects impulse noise from relay and motor switching transients.
    uint16_t samples[5];
    for (uint8_t i = 0; i < 5; i++)
        samples[i] = analogRead(ROTOR_ANALOG_AZ_PIN);
    for (uint8_t i = 1; i < 5; i++)   // insertion sort the 5 samples
    {
        uint16_t value = samples[i];
        int8_t j = i - 1;
        while (j >= 0 && samples[j] > value)
        {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = value;
    }
    RotorPosCounts_raw = samples[2];   // median

    RotorPosCounts = map(RotorPosCounts_raw, map_pos_low_Counts, map_pos_high_Counts, 0, 1023);
    if (DBG==4)
    {
        Serial.print("RTR1-Rotor Pos Counts =");
        Serial.println(RotorPosCounts);
    }
}
// 
//____________________________________ rotor_position_volts _________________________________________________
//
// Convert ADC voltage to compass heading
void rotor_position_volts(void)
{
    RotorPosV = RotorPosCounts_raw * (Vref/1024);
    if (DBG==4)
    {
        Serial.print("RTR1-Rotor Pos Volts =");
        Serial.println(RotorPosV);
    }
}
// 
//____________________________________ rotor_position_AZ _________________________________________________
//
// Convert counts to degrees using 360 scale
void rotor_position_AZ(void)
{
    rotor_position_counts();
    RotorAZ_raw = ((360*RotorPosCounts)/ADC_COUNTS);
    RotorAZ = (float) RotorAZ_raw + RotorAZ_Offset + RotorAZ_StartPos;
    if (RotorAZ > 360)
        RotorAZ -= 360;
    if (RotorAZ < 0)
        RotorAZ += 360; 
    if (RotorAZ > 360)
        RotorAZ -= 360;
    if (RotorAZ < 0)
        RotorAZ += 360;
    RotorAZ_raw += RotorAZ_StartPos + RotorAZ_Offset;
    if (DBG==4)
    {
      Serial.print("RTR1-RotorAZ_raw =");
      Serial.print(RotorAZ_raw);
      Serial.print("  RotorAZ =");
      Serial.println(RotorAZ);      
    }
}
// 
//____________________________________ load_presets _________________________________________________
//       
void load_presets(void)
{
    // set up test presets
    Preset[0] = 8.0;    // Mt Baker, Cascades
    Preset[1] = 30.0;   // Mt Pilchuck, Cascades
    Preset[2] = 62.0;   // Glacier Peak, Cascades
    Preset[3] = 91.0;   // Mt Index, Cascades
    Preset[4] = 144.0;  // Mt Si, Cascades
    Preset[5] = 169.0;  // Mt Rainier, Cascades
    Preset[6] = 261.0;  // The Brothers, Olympics
    Preset[7] = 279.0;  // Baldy, Olympics
    Preset[8] = 330.0;  // Cultus Mtn, Cascades
    Preset[9] = 359.0;  // North
}

void send_status(void)
{
    Serial.println((char*) tx_buffer);
    enet_write(tx_buffer, 1);
}

void reboot(void) 
{
    // The AVR watchdog macros are no-ops on Teensy 4.x, so the old wdt_enable + spin
    // never reset and hung here forever. Use the ARM system reset request instead.
    Serial.println("RTR1-Rebooting now");
    Serial.flush();
    delay(10);
    SCB_AIRCR = 0x05FA0004;   // Teensy 4.x system reset
    while(1) {}               // wait for the reset to take effect
}
