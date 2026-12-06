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
#include "Rotor-Controller-UDP-Server.h"
#include <avr/wdt.h>
#if defined(RFPM_ROTATOR_FILE_CONFIG) && defined(RFPM_ROTATOR_RECOVERY_INTERLOCK)
#error "Choose either file configuration or the experimental EEPROM interlock"
#endif
#if defined(RFPM_ROTATOR_UDP_MIGRATION) && !defined(RFPM_ROTATOR_FILE_CONFIG)
#error "UDP migration requires experimental file configuration"
#endif
#if defined(RFPM_ROTATOR_UDP_RESTORE) && !defined(RFPM_ROTATOR_FILE_CONFIG)
#error "UDP restore requires experimental file configuration"
#endif
#ifdef RFPM_ROTATOR_FILE_CONFIG
#include <LittleFS.h>
#include <RFPM_ConfigStore.h>
#include <RFPM_ConfigMigration.h>
#include <RFPM_RecoveryStorage.h>
#include <RFPM_RestoreValidation.h>
#include <RFPM_RecoveryStatus.h>

static RFPM_ConfigStorage rotor_config_storage;
using RotorConfigStore = RFPM_ConfigStore<18>;
static bool rotor_config_ready = false;
static RFPM_RecoveryStatus::State rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
static uint8_t rotor_config_image[18] = {};
static uint8_t rotor_factory_image[18] = {'G'};

bool rotor_config_valid(const uint8_t *image, size_t size)
{
  return RFPM_RestoreValidation::rotator_v1(image, size).issue ==
         RFPM_RestoreValidation::Issue::None;
}

void rotor_encode_config(uint8_t *image)
{
  memcpy(image + 2, &map_pos_low_Counts, 2);
  memcpy(image + 4, &map_pos_high_Counts, 2);
  memcpy(image + 6, &manual_limit_CW, 2);
  memcpy(image + 8, &manual_limit_CCW, 2);
  memcpy(image + 10, &RotorAZ_StartPos, 2);
  image[12] = STALL_DETECT_DISTANCE;
  memcpy(image + 13, &STALL_TIMEOUT, 2);
  image[15] = Rotor_StopBand;
  memcpy(image + 16, &RotorAZ_Offset, 2);
}

void rotor_apply_config(const uint8_t *image)
{
  memcpy(&map_pos_low_Counts, image + 2, 2);
  memcpy(&map_pos_high_Counts, image + 4, 2);
  memcpy(&manual_limit_CW, image + 6, 2);
  memcpy(&manual_limit_CCW, image + 8, 2);
  memcpy(&RotorAZ_StartPos, image + 10, 2);
  STALL_DETECT_DISTANCE = image[12];
  memcpy(&STALL_TIMEOUT, image + 13, 2);
  Rotor_StopBand = image[15];
  memcpy(&RotorAZ_Offset, image + 16, 2);
}

bool rotor_save_file_config(const uint8_t *image)
{
  const bool was_ready = rotor_config_ready;
  lfs_t *filesystem = rotor_config_storage.filesystem();
  rotor_config_ready = false;
  rotor_recovery_status = RFPM_RecoveryStatus::State::Pending;
  MoveRotor = STOP;
  MovetoPreset = OFF;
  RotorTargetAZ = 0;
  allOff();
  if (!was_ready || !filesystem || !image) {
    rotor_recovery_status = RFPM_RecoveryStatus::State::Error;
    Serial.println("RTR1-ERROR - Configuration save unavailable; motion inhibited");
    snprintf((char *)tx_buffer, sizeof(tx_buffer), "RTR1-ERROR - Configuration save unavailable; motion inhibited");
    send_status();
    return false;
  }
  RotorConfigStore store(*filesystem, 2);
  uint8_t verified[sizeof rotor_config_image];
  if (!store.stage(image, RFPM_CRC32::compute(image, sizeof rotor_config_image), rotor_config_valid) ||
      !store.commit(rotor_config_valid) ||
      store.load_active(verified, rotor_config_valid) != RotorConfigStore::Status::Ready ||
      memcmp(verified, image, sizeof verified) != 0) {
    rotor_recovery_status = RFPM_RecoveryStatus::State::Error;
    Serial.println("RTR1-ERROR - Configuration save failed; motion inhibited");
    snprintf((char *)tx_buffer, sizeof(tx_buffer), "RTR1-ERROR - Configuration save failed; motion inhibited");
    send_status();
    return false;
  }
  memcpy(rotor_config_image, verified, sizeof verified);
  rotor_apply_config(rotor_config_image);
  rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
  rotor_config_ready = true;
  return true;
}
#endif
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
#include <LittleFS.h>
#include <RFPM_Recovery.h>
#include <RFPM_RecoveryStorage.h>
#include <RFPM_RestoreValidation.h>
#include <RFPM_RecoveryStatus.h>
#include <RFPM_EEPROMCapture.h>

static RFPM_RecoveryStorage rotor_recovery_storage;
static_assert(E2END + 1 == 4284, "Full recovery capture requires Teensy 4.1 EEPROM");
using RotorFullEEPROMCapture = RFPM_FullEEPROMCapture<4284, 128>;
static RotorFullEEPROMCapture rotor_full_capture;
static RFPM_EEPROMWriteRevision rotor_eeprom_revision;
static RFPM_EEPROMWriteGate rotor_eeprom_gate;
using RotorEEPROMObservers = RFPM_EEPROMWriteObservers<RotorFullEEPROMCapture, RFPM_EEPROMWriteRevision>;
static RotorEEPROMObservers rotor_eeprom_observers(rotor_full_capture, rotor_eeprom_revision);
static RFPM_TrackedEEPROM<EEPROMClass, RotorEEPROMObservers>
    rotor_eeprom(EEPROM, rotor_eeprom_observers);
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
#if !defined(RFPM_ROTATOR_RECOVERY_INTERLOCK) && !defined(RFPM_ROTATOR_FILE_CONFIG)
static EEPROMClass &rotor_eeprom = EEPROM;
#endif

bool rotor_motion_allowed()
{
#if defined(RFPM_ROTATOR_FILE_CONFIG)
  return rotor_config_ready;
#elif defined(RFPM_ROTATOR_RECOVERY_INTERLOCK)
  return rotor_recovery_ready;
#else
  return true;
#endif
}

#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
void rotor_eeprom_write_rejected()
{
  rotor_recovery_ready = false;
  rotor_recovery_status = RFPM_RecoveryStatus::State::Error;
  MoveRotor = STOP;
  MovetoPreset = OFF;
  RotorTargetAZ = 0;
  allOff();
  snprintf((char *)tx_buffer, sizeof(tx_buffer), "RTR1-ERROR - EEPROM write blocked by recovery");
  send_status();
}
#endif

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
  ROTOR_PROTO_SERIAL.begin(9600);   // GS232 / EasyComm II on SerialUSB1 (COM13 / ttyACM1)
  RFPM_FeatureConfig::load(rotor_features, true, [](size_t addr) { return EEPROM.read(addr); });
  analogReadResolution(10);   // position math expects 0-1023 counts
  analogReadAveraging(32);    // hardware-average each analogRead for a quieter position reading
  digitalWrite(LED, OFF);
  // set pinMode here to prevent all relays from turning on at once.
  send_pin_Status();
  init_relay_state();
  enet_start();

#ifdef RFPM_ROTATOR_FILE_CONFIG
  rotor_encode_config(rotor_factory_image);
  rotor_config_ready = false;
  rotor_recovery_status = RFPM_RecoveryStatus::State::Unavailable;
  const auto config_mount = rotor_config_storage.mount();
  if (config_mount == RFPM_ConfigStorage::MountResult::Blank)
      rotor_recovery_status = RFPM_RecoveryStatus::State::Blank;
  else if (config_mount == RFPM_ConfigStorage::MountResult::Mounted &&
           rotor_config_storage.filesystem())
  {
      RotorConfigStore store(*rotor_config_storage.filesystem(), 2);
      switch (store.load_active(rotor_config_image, rotor_config_valid)) {
          case RotorConfigStore::Status::Ready:
              rotor_apply_config(rotor_config_image);
              rotor_config_ready = true;
              rotor_recovery_status = RFPM_RecoveryStatus::State::Ready;
              break;
          case RotorConfigStore::Status::Missing:
              rotor_recovery_status = RFPM_RecoveryStatus::State::Unprovisioned;
              break;
          case RotorConfigStore::Status::Interrupted:
              rotor_recovery_status = RFPM_RecoveryStatus::State::RecoveryRequired;
              break;
          case RotorConfigStore::Status::Invalid:
              rotor_recovery_status = RFPM_RecoveryStatus::State::InvalidImage;
              break;
          case RotorConfigStore::Status::StorageError:
              rotor_recovery_status = RFPM_RecoveryStatus::State::Error;
              break;
      }
  }
  if (rotor_config_ready)
      Serial.println("RTR1-File configuration loaded");
  else
      Serial.println("RTR1-ERROR - File configuration unavailable; motion inhibited");
#elif defined(RFPM_ROTATOR_RECOVERY_INTERLOCK)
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
          case RFPM_Recovery::State::Ready: {
              const auto binding = journal.ready_binding();
              if (binding != RFPM_Recovery::ReadyBinding::Absent) {
                  rotor_recovery_status = binding == RFPM_Recovery::ReadyBinding::Present ?
                      RFPM_RecoveryStatus::State::RecoveryRequired : RFPM_RecoveryStatus::State::Error;
                  break;
              }
              rotor_recovery_ready = rotor_recovery_image_valid();
              rotor_recovery_status = rotor_recovery_ready ? RFPM_RecoveryStatus::State::Ready :
                                                             RFPM_RecoveryStatus::State::InvalidImage;
              break;
          }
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
      rotor_eeprom.update(0,'G');  // mark EEPROM as programmed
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
    if (enet_stack_started)
        Ethernet.loop();
    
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
                    {
                        enet_ready = 1;
                        rotor_apply_features();
                    }
                    else
                        Serial.println("RTR1-Ethernet UDP listen failed; will retry.");
                }
            }
        }
    }
    enet_read();   // sets rx_count if there is data
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
    enet_service_maintenance_reboot();
    if (enet_maintenance_reboot_pending()) return;
#endif
    rotctld_poll();
    web_server_poll();
    serial_proto_poll();
    if (rx_count!=0)
      get_remote_cmd();       // scan buffer for command strings
    
    #ifdef STRESS_TEST_RELAYS
        stress_test_relays();
    #endif
  
    // Run the rotor control tick faster while moving for finer slowdown/stop precision
    // and quicker stall detection. Idle tick stays at 200ms.
    if ((millis() - rotor_state_time) > (unsigned long)((MoveRotor || MovetoPreset || rotor_bump_dir) ? 50 : 200))
    {
        rotor_state_time = millis();
        if (!rotor_motion_allowed())
        {
            if (MoveRotor || MovetoPreset || rotor_bump_dir)
                allOff();
            MoveRotor = STOP;
            MovetoPreset = OFF;
            RotorTargetAZ = 0;
            return;
        }
        Rotor_state();   // reads the positions updating sposition variables
        if (rotor_bump_dir != STOP)
        {
            if ((long)(millis() - rotor_bump_until_ms) >= 0)
            {
                allOff();
                Serial.println("RTR1-BUMP DONE");
            }
            else if (rotor_relays_ready())
            {
                if (rotor_bump_dir == CW) rightFast();
                else if (rotor_bump_dir == CCW) leftFast();
            }
            return;
        }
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
    const uint16_t raw_median = samples[2];   // burst median

    // Two-mode temporal filter to suppress transmitter RFI wobble on A0:
    // - Moving: responsive EMA (alpha 0.55) so slowdown/stop accuracy stays crisp.
    // - Idle:   spike-clamped slow EMA (alpha 0.15) + 1.5-count deadband so brief
    //           RF bursts or 1-count jitter do not move the needle while stopped.
    static bool filter_init = false;
    static float filtered_counts = 0.0f;
    const bool is_moving = (MoveRotor != STOP) || (MovetoPreset != OFF) || (rotor_bump_dir != STOP);
    if (!filter_init)
    {
        filtered_counts = (float)raw_median;
        RotorPosCounts_raw = raw_median;
        filter_init = true;
    }
    else if (is_moving)
    {
        filtered_counts += 0.55f * ((float)raw_median - filtered_counts);
        RotorPosCounts_raw = (uint16_t)lroundf(filtered_counts);
    }
    else
    {
        float delta = (float)raw_median - filtered_counts;
        if (delta > 4.0f) delta = 4.0f;
        else if (delta < -4.0f) delta = -4.0f;
        filtered_counts += 0.15f * delta;
        if (fabsf(filtered_counts - (float)RotorPosCounts_raw) >= 1.5f)
            RotorPosCounts_raw = (uint16_t)lroundf(filtered_counts);
    }

    long mapped_counts = map(RotorPosCounts_raw, map_pos_low_Counts, map_pos_high_Counts, 0, 1023);
    if (mapped_counts < 0) mapped_counts = 0;
    if (mapped_counts > 1023) mapped_counts = 1023;
    RotorPosCounts = (uint16_t)mapped_counts;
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
#ifndef RFPM_ROTATOR_FILE_CONFIG
    Serial.println("RTR1-Rebooting now");
    Serial.flush();
    delay(10);
#endif
    SCB_AIRCR = 0x05FA0004;   // Teensy 4.x system reset
    while(1) {}               // wait for the reset to take effect
}
