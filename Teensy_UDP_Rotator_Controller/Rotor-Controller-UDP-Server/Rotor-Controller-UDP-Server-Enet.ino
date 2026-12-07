/*
   Ethenet UDP functions, part of Rotor-Controller-UDP-Server
   
 This sketch receives UDP message commands from a client to turn a rotator and sends rotator position
 information back to the client.

January 2021
K7MDL

 This code is in the public domain.
 */

#include "RotorSnapshot.h"
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
#include "RotorMaintenanceReboot.h"

static RotorMaintenanceReboot maintenance_reboot;
static IPAddress maintenance_peer;
static uint16_t maintenance_port;

void enet_service_maintenance_reboot() {
    if (maintenance_reboot.due(millis())) reboot();
}

bool enet_maintenance_reboot_pending() {
    return maintenance_reboot.pending();
}

void enet_schedule_maintenance_reboot(IPAddress peer, uint16_t port,
                                      const char *request, size_t length) {
    maintenance_peer = peer;
    maintenance_port = port;
    if (!maintenance_reboot.begin(request, length, millis())) {
        Serial.println("RTR1-ERROR - Invalid maintenance reboot nonce");
        reboot();
    }
}
#endif
#ifdef RFPM_ROTATOR_UDP_MIGRATION
#include "RotorMigration.h"
#endif
#ifdef RFPM_ROTATOR_UDP_RESTORE
#include "RotorFileRestore.h"
#include "RotorConfigRecovery.h"
#include "RotorHistory.h"
#endif

static_assert(sizeof(map_pos_low_Counts) == 2 && sizeof(map_pos_high_Counts) == 2 &&
              sizeof(manual_limit_CW) == 2 && sizeof(manual_limit_CCW) == 2 &&
              sizeof(RotorAZ_StartPos) == 2 && sizeof(STALL_DETECT_DISTANCE) == 1 &&
              sizeof(STALL_TIMEOUT) == 2 && sizeof(Rotor_StopBand) == 1 &&
              sizeof(RotorAZ_Offset) == 2, "Rotator snapshot EEPROM layout changed");

static uint8_t enet_device_mac[6];
// 
//____________________________________ enet_read _________________________________________________
//
uint8_t enet_read(void)
{
  //  experiment with this -->   udp.listen( true );           // and wait for incoming message

     if (!enet_ready)   // skip if no enet connection
         return 0;
     
     rx_count = 0;
     int count = 0; 

     // if there's data available, read a packet
     count = Udp.parsePacket();      
     rx_buffer[0] = _NULL;
     if (count > 0)
     {
          if (count > 255 || count >= (int)(sizeof(sdata) - (pSdata2 - sdata)))
          {
              Serial.println("RTR1-ENET packet too large for command buffer");
              return 0;
          }
          if (Udp.read(rx_buffer, count) != count)
          {
              Serial.println("RTR1-ENET packet read failed");
              return 0;
          }
          rx_buffer[count] = '\0';
          IPAddress sender_ip = Udp.remoteIP();
          uint16_t sender_port = Udp.remotePort();
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
          if (strncmp((char *)rx_buffer, "RFPM_MAINT_ACK_V1,", 18) == 0) {
              if (maintenance_reboot.pending() && sender_ip == maintenance_peer &&
                  sender_port == maintenance_port &&
                  maintenance_reboot.acknowledge((char *)rx_buffer, count, millis())) {
                  char response[48];
                  const int length = snprintf(response, sizeof response, "%s,ACCEPTED", (char *)rx_buffer);
                  if (length <= 0 || (size_t)length >= sizeof response ||
                      !Udp.beginPacket(sender_ip, sender_port) ||
                      Udp.write((const uint8_t *)response, length) != (size_t)length || !Udp.endPacket())
                      Serial.println("RTR1-ENET maintenance acknowledgement confirmation failed");
              }
              return 0;
          }
#endif
#if defined(RFPM_ROTATOR_RECOVERY_INTERLOCK) || defined(RFPM_ROTATOR_FILE_CONFIG)
          char recovery_response[128];
          if (RFPM_RecoveryStatus::response((char *)rx_buffer, count, "rotator-v1",
                                            enet_device_mac, rotor_recovery_status,
                                            recovery_response, sizeof(recovery_response)))
          {
              const size_t length = strlen(recovery_response);
              if (!length || !Udp.beginPacket(sender_ip, sender_port) ||
                  Udp.write((const uint8_t *)recovery_response, length) != length || !Udp.endPacket())
                  Serial.println("RTR1-ENET recovery status response failed");
              return 0;
          }
#endif
#if defined(RFPM_ROTATOR_UDP_MIGRATION) || defined(RFPM_ROTATOR_UDP_RESTORE)
          if (maintenance_reboot.pending()) return 0;
#endif
#ifdef RFPM_ROTATOR_FILE_CONFIG
#ifdef RFPM_ROTATOR_UDP_RESTORE
          char config_recovery_response[160];
          bool recovery_reboot = false;
          if (RotorConfigRecovery::response(
                  (char *)rx_buffer, count, enet_device_mac, rotor_config_ready,
                  rotor_recovery_status,
                  [](bool keep_new) {
                      lfs_t *filesystem = rotor_config_storage.filesystem();
                      if (!filesystem) return RotorConfigRecovery::Outcome::Unknown;
                      RotorConfigStore store(*filesystem, 2);
                      if (!store.resolve_interrupted(keep_new, rotor_config_valid))
                          return RotorConfigRecovery::Outcome::Unknown;
                      return RotorConfigRecovery::Outcome::Resolved;
                  },
                  [](size_t version) {
                      lfs_t *filesystem = rotor_config_storage.filesystem();
                      if (!filesystem) return RotorConfigRecovery::Outcome::Unknown;
                      RotorConfigStore store(*filesystem, 2);
                      if (!store.recover_invalid_active(version, rotor_config_valid))
                          return RotorConfigRecovery::Outcome::RecoveryRequired;
                      return RotorConfigRecovery::Outcome::Recovered;
                  },
                  config_recovery_response, sizeof config_recovery_response, recovery_reboot))
          {
              const size_t length = strlen(config_recovery_response);
              bool sent = false;
              if (length && Udp.beginPacket(sender_ip, sender_port)) {
                  const size_t written = Udp.write((const uint8_t *)config_recovery_response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent) Serial.println("RTR1-ENET config recovery response failed");
              if (recovery_reboot)
                  enet_schedule_maintenance_reboot(sender_ip, sender_port, (char *)rx_buffer, count);
              return 0;
          }
          char history_response[160];
          if (RotorHistory::response(
                  (char *)rx_buffer, count, enet_device_mac,
                  rotor_config_ready && rotor_recovery_status == RFPM_RecoveryStatus::State::Ready,
                  [](size_t version, uint8_t *image, size_t size) {
                      lfs_t *filesystem = rotor_config_storage.filesystem();
                      if (!filesystem || size != sizeof rotor_config_image) return false;
                      RotorConfigStore store(*filesystem, 2);
                      return store.load_version(version, image, rotor_config_valid) ==
                             RotorConfigStore::Status::Ready;
                  }, history_response, sizeof history_response))
          {
              const size_t length = strlen(history_response);
              bool sent = false;
              if (length && Udp.beginPacket(sender_ip, sender_port)) {
                  const size_t written = Udp.write((const uint8_t *)history_response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent) Serial.println("RTR1-ENET history response failed");
              return 0;
          }
          char restore_response[128];
          bool restore_reboot = false;
          if (RotorFileRestore::response(
                  (char *)rx_buffer, count, enet_device_mac, rotor_config_ready,
                  rotor_recovery_status, rotor_config_image, rotor_config_valid,
                  []() {
                      MoveRotor = STOP;
                      MovetoPreset = OFF;
                      RotorTargetAZ = 0;
                      allOff();
                  },
                  [](const uint8_t *expected, const uint8_t *candidate, size_t size) {
                      lfs_t *filesystem = rotor_config_storage.filesystem();
                      if (!filesystem || size != sizeof rotor_config_image)
                          return RotorFileRestore::Outcome::Unknown;
                      RotorConfigStore store(*filesystem, 2);
                      uint8_t verified[sizeof rotor_config_image];
                      if (store.load_active(verified, rotor_config_valid) != RotorConfigStore::Status::Ready ||
                          memcmp(verified, expected, sizeof verified) != 0)
                          return RotorFileRestore::Outcome::Unknown;
                      if (memcmp(verified, candidate, sizeof verified) == 0)
                          return RotorFileRestore::Outcome::Unchanged;
                      if (!store.stage(candidate, RFPM_CRC32::compute(candidate, size), rotor_config_valid) ||
                          !store.commit(rotor_config_valid) ||
                          store.load_active(verified, rotor_config_valid) != RotorConfigStore::Status::Ready ||
                          memcmp(verified, candidate, sizeof verified) != 0)
                          return RotorFileRestore::Outcome::Unknown;
                      return RotorFileRestore::Outcome::Restored;
                  }, restore_response, sizeof restore_response, restore_reboot))
          {
              const size_t length = strlen(restore_response);
              bool sent = false;
              if (length && Udp.beginPacket(sender_ip, sender_port)) {
                  const size_t written = Udp.write((const uint8_t *)restore_response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent) Serial.println("RTR1-ENET file restore response failed");
              if (restore_reboot)
                  enet_schedule_maintenance_reboot(sender_ip, sender_port, (char *)rx_buffer, count);
              return 0;
          }
#endif
#ifdef RFPM_ROTATOR_UDP_MIGRATION
          char migration_response[128];
          bool migration_reboot = false;
          if (RotorMigration::response(
                  (char *)rx_buffer, count, enet_device_mac, rotor_config_ready,
                  rotor_recovery_status,
                  []() {
                      MoveRotor = STOP;
                      MovetoPreset = OFF;
                      RotorTargetAZ = 0;
                      allOff();
                  },
                  [](const uint8_t *expected, size_t size) {
                      const auto result = RFPM_ConfigMigration::import_legacy<18>(
                          rotor_config_storage, EEPROM, 2, true, rotor_config_valid,
                          [expected, size](const uint8_t *image, size_t length) {
                              return length == size && memcmp(image, expected, size) == 0;
                          });
                      using Result = RFPM_ConfigMigration::Result;
                      switch (result) {
                          case Result::ImportedNeedsReboot: return RotorMigration::Outcome::Imported;
                          case Result::AlreadyConfigured: return RotorMigration::Outcome::AlreadyConfigured;
                          case Result::UnsupportedLegacy:
                          case Result::InvalidLegacy: return RotorMigration::Outcome::Invalid;
                          case Result::BackupFailed: return RotorMigration::Outcome::Mismatch;
                          case Result::StorageUnavailable:
                          case Result::RecoveryRequired:
                          case Result::ConfirmationRequired: return RotorMigration::Outcome::Unavailable;
                          case Result::WriteOutcomeUnknown: return RotorMigration::Outcome::Unknown;
                      }
                      return RotorMigration::Outcome::Unknown;
                  }, migration_response, sizeof migration_response, migration_reboot))
          {
              const size_t length = strlen(migration_response);
              bool sent = false;
              if (length && Udp.beginPacket(sender_ip, sender_port)) {
                  const size_t written = Udp.write((const uint8_t *)migration_response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent) Serial.println("RTR1-ENET migration response failed");
              if (migration_reboot)
                  enet_schedule_maintenance_reboot(sender_ip, sender_port, (char *)rx_buffer, count);
              return 0;
          }
#endif
          if (strncmp((char *)rx_buffer, "RFPM_LEGACY_V1", 14) == 0)
          {
              char response[160];
              if (rotor_recovery_status != RFPM_RecoveryStatus::State::Blank &&
                  rotor_recovery_status != RFPM_RecoveryStatus::State::Unprovisioned)
                  snprintf(response, sizeof(response), "RFPM_LEGACY_V1,INTERLOCK");
              else if (!RotorSnapshot::legacy_response((char *)rx_buffer, count, enet_device_mac,
                                                        response, sizeof(response)))
                  snprintf(response, sizeof(response), "RFPM_LEGACY_V1,ERROR");
              bool sent = false;
              if (Udp.beginPacket(sender_ip, sender_port))
              {
                  const size_t length = strlen(response);
                  const size_t written = Udp.write((const uint8_t *)response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent)
                  Serial.println("RTR1-ENET legacy snapshot response failed");
              return 0;
          }
#endif
          if (strncmp((char *)rx_buffer, "RFPM_SNAPSHOT_V1", 16) == 0)
          {
              char response[160];
#if defined(RFPM_ROTATOR_RECOVERY_INTERLOCK) || defined(RFPM_ROTATOR_FILE_CONFIG)
              if (!rotor_motion_allowed())
                  snprintf(response, sizeof(response), "RFPM_SNAPSHOT_V1,INTERLOCK");
              else
#endif
#ifdef RFPM_ROTATOR_FILE_CONFIG
              if (!RotorSnapshot::response_image((char *)rx_buffer, count, enet_device_mac,
                                                 rotor_config_image, sizeof rotor_config_image,
                                                 response, sizeof(response)))
#else
              if (!RotorSnapshot::response((char *)rx_buffer, count, enet_device_mac,
                                           response, sizeof(response)))
#endif
                  snprintf(response, sizeof(response), "RFPM_SNAPSHOT_V1,ERROR");
              bool sent = false;
              if (Udp.beginPacket(sender_ip, sender_port))
              {
                  const size_t length = strlen(response);
                  const size_t written = Udp.write((const uint8_t *)response, length);
                  sent = Udp.endPacket() && written == length;
              }
              if (!sent)
                  Serial.println("RTR1-ENET snapshot response failed");
              return 0;
          }
          if (strncmp((char *)rx_buffer, "RFPM_FEATURES_V1,", 17) == 0)
          {
              const char *serial_info = "Serial=Debug Console (115200);SerialUSB1=GS232/EasyComm II (9600);SerialUSB2=Unused";
              char feat_resp[256];
              size_t flen = 0;
              if (strcmp((char *)rx_buffer, "RFPM_FEATURES_V1,GET") == 0) {
                  flen = RFPM_FeatureConfig::format_response(rotor_features, "rotator", serial_info, feat_resp, sizeof(feat_resp));
              } else if (strcmp((char *)rx_buffer, "RFPM_FEATURES_V1,RESET_PWD") == 0 ||
                         strcmp((char *)rx_buffer, "RFPM_FEATURES_V1,CLEAR_AUTH") == 0) {
                  RFPM_FeatureConfig::clear_credentials(rotor_features);
                  RFPM_FeatureConfig::save(rotor_features, [](size_t addr, uint8_t v) { EEPROM.update(addr, v); });
                  flen = RFPM_FeatureConfig::format_response(rotor_features, "rotator", serial_info, feat_resp, sizeof(feat_resp));
              } else if (strncmp((char *)rx_buffer, "RFPM_FEATURES_V1,SET_AUTH,", 26) == 0) {
                  uint8_t salt[RFPM_FeatureConfig::SALT_LEN] = {};
                  uint32_t seed[4] = {
                      micros(),
                      ARM_DWT_CYCCNT,
                      (uint32_t)analogRead(A0) ^ ((uint32_t)millis() << 12),
                      HW_OCOTP_MAC0 ^ HW_OCOTP_MAC1
                  };
                  uint8_t digest[RFPM_FeatureConfig::HASH_LEN] = {};
                  RFPM_FeatureConfig::detail::Sha256 sha;
                  sha.init();
                  sha.update(reinterpret_cast<const uint8_t *>(seed), sizeof(seed));
                  sha.finish(digest);
                  memcpy(salt, digest, sizeof(salt));
                  if (RFPM_FeatureConfig::apply_set_auth_command((char *)rx_buffer, rotor_features, salt)) {
                      RFPM_FeatureConfig::save(rotor_features, [](size_t addr, uint8_t v) { EEPROM.update(addr, v); });
                      flen = RFPM_FeatureConfig::format_response(rotor_features, "rotator", serial_info, feat_resp, sizeof(feat_resp));
                  } else {
                      flen = (size_t)snprintf(feat_resp, sizeof(feat_resp), "RFPM_FEATURES_V1,ERROR");
                  }
              } else if (RFPM_FeatureConfig::apply_set_command((char *)rx_buffer, rotor_features)) {
                  RFPM_FeatureConfig::save(rotor_features, [](size_t addr, uint8_t v) { EEPROM.update(addr, v); });
                  rotor_apply_features();
                  flen = RFPM_FeatureConfig::format_response(rotor_features, "rotator", serial_info, feat_resp, sizeof(feat_resp));
              } else {
                  flen = (size_t)snprintf(feat_resp, sizeof(feat_resp), "RFPM_FEATURES_V1,ERROR");
              }
              if (flen && Udp.beginPacket(sender_ip, sender_port)) {
                  Udp.write((const uint8_t *)feat_resp, flen);
                  Udp.endPacket();
              }
              return 0;
          }
          if (enet_caller_known && millis() - enet_caller_last_seen >= ENET_CALLER_TIMEOUT_MS)
              enet_caller_known = false;
          bool is_owner = enet_caller_known && sender_ip == enet_caller_ip && sender_port == enet_caller_port;
          if (strcmp((char *)rx_buffer, "RFPM_RELEASE") == 0)
          {
              if (is_owner)
                  enet_caller_known = false;
              return 0;
          }
          if (enet_caller_known && !is_owner)
          {
              Udp.beginPacket(sender_ip, sender_port);
              Udp.write("RTR1-BUSY");
              if (!Udp.endPacket())
                  Serial.println("RTR1-ENET busy response failed");
              return 0;
          }
          if (!enet_caller_known)
          {
              enet_caller_ip = sender_ip;
              enet_caller_port = sender_port;
              enet_caller_known = true;
              pSdata1 = pSdata2 = sdata;
              sdata[0] = '\0';
          }
          enet_caller_last_seen = millis();
          if (strcmp((char *)rx_buffer, "RFPM_KEEPALIVE") == 0 ||
              strcmp((char *)rx_buffer, "RFPM_SUBSCRIBE") == 0)
              return 0;
          rx_count = count;          
          Serial.println(rx_count);
          Serial.println((char *) rx_buffer);
          
          // initially p1 = p2.  parser will move p1 up to p2 and when they are equal, buffer is empty, parser will reset p1 and p2 back to start of sData         
          memcpy(pSdata2, rx_buffer, rx_count+1);   // append the new buffer data to current end marked by pointer 2        
          pSdata2 += rx_count;                      // Update the end pointer position. The function processing chars will update the p1 and p2 pointer             
          rx_count = pSdata2 - pSdata1;             // update count for total unread chars. 
          //DBG_Serial.println(rx_count);  
     }
     rx_buffer[0] = '\0';
     return rx_count;
}
// 
//____________________________________ enet_write _________________________________________________
//
uint8_t enet_write(uint8_t *tx_buffer, uint8_t tx_count)
{   
   if (enet_ready && enet_caller_known)
   {
       if (DBG==6) Serial.print("RTR1-ENET Write: ");
       if (DBG==6) Serial.println((char *) tx_buffer);
       Udp.beginPacket(enet_caller_ip, enet_caller_port);
       Udp.write((char *) tx_buffer);
       if (Udp.endPacket())
           return 1;
       Serial.println("RTR1-ENET Write Failed");
   }
   return 0;
} 
// 
//____________________________________ enet_start _________________________________________________
//
void enet_start(void)
{
  char dbg_buf[64];
  enet_ready = 0;
  teensyMAC(enet_device_mac);
  snprintf(dbg_buf, sizeof(dbg_buf), "RTR1-MAC = %02X:%02X:%02X:%02X:%02X:%02X", enet_device_mac[0], enet_device_mac[1], enet_device_mac[2], enet_device_mac[3], enet_device_mac[4], enet_device_mac[5]);
  Serial.println(dbg_buf);
  // Non-blocking: QNEthernet::Ethernet.begin() initializes lwIP and starts DHCP
  // asynchronously without waiting for link or an IP lease. The main loop calls
  // Ethernet.loop() and polls localIP() to finish bring-up, so rotor control and
  // stall detection are never delayed by networking.
  Ethernet.setMACAddress(enet_device_mac);
  Ethernet.begin();
  enet_stack_started = 1;
}
/*  Mod required for NativeEthernet.cpp file in Ethernet.begin class.  
 *   At end of the function is a statement that hangs if no ethernet cable is connected.  
 *   
 *   while(!link_status){
 *      return;
 *   }
 *   
 *   You can never progress to use the link status function to query if a cable is connected and the program is halted.
 *    
 *   Add the below to let it escape.  Use the enet_ready flag to signal if enet started OK or not.  
 *   
    uint16_t escape_counter = 0;
    while(!link_status && escape_counter < 200){
        escape_counter++;
        Serial.println("RTR1-Waiting for Link Status");
        delay(10);
        return;
    }  
 *
 */
// 
//____________________________________ teensyMAC _________________________________________________
//
void teensyMAC(uint8_t *mac) {

  static char teensyMac[32];   // must fit "RTR1-MAC: " + 17-char MAC + null (28 bytes)
  
  #if defined (HW_OCOTP_MAC1) && defined(HW_OCOTP_MAC0)
    Serial.println("RTR1-using HW_OCOTP_MAC* - see https://forum.pjrc.com/threads/57595-Serial-amp-MAC-Address-Teensy-4-0");
    for(uint8_t by=0; by<2; by++) mac[by]=(HW_OCOTP_MAC1 >> ((1-by)*8)) & 0xFF;
    for(uint8_t by=0; by<4; by++) mac[by+2]=(HW_OCOTP_MAC0 >> ((3-by)*8)) & 0xFF;

    #define MAC_OK

  #else
    
    mac[0] = 0x04;
    mac[1] = 0xE9;
    mac[2] = 0xE5;

    uint32_t SN=0;
    __disable_irq();
    
    #if defined(HAS_KINETIS_FLASH_FTFA) || defined(HAS_KINETIS_FLASH_FTFL)
      Serial.println("RTR1-using FTFL_FSTAT_FTFA - vis teensyID.h - see https://github.com/sstaub/TeensyID/blob/master/TeensyID.h");
      
      FTFL_FSTAT = FTFL_FSTAT_RDCOLERR | FTFL_FSTAT_ACCERR | FTFL_FSTAT_FPVIOL;
      FTFL_FCCOB0 = 0x41;
      FTFL_FCCOB1 = 15;
      FTFL_FSTAT = FTFL_FSTAT_CCIF;
      while (!(FTFL_FSTAT & FTFL_FSTAT_CCIF)) ; // wait
      SN = *(uint32_t *)&FTFL_FCCOB7;

      #define MAC_OK
      
    #elif defined(HAS_KINETIS_FLASH_FTFE)
      Serial.println("RTR1-using FTFL_FSTAT_FTFE - vis teensyID.h - see https://github.com/sstaub/TeensyID/blob/master/TeensyID.h");
      
      kinetis_hsrun_disable();
      FTFL_FSTAT = FTFL_FSTAT_RDCOLERR | FTFL_FSTAT_ACCERR | FTFL_FSTAT_FPVIOL;
      *(uint32_t *)&FTFL_FCCOB3 = 0x41070000;
      FTFL_FSTAT = FTFL_FSTAT_CCIF;
      while (!(FTFL_FSTAT & FTFL_FSTAT_CCIF)) ; // wait
      SN = *(uint32_t *)&FTFL_FCCOBB;
      kinetis_hsrun_enable();

      #define MAC_OK
      
    #endif
    
    __enable_irq();

    for(uint8_t by=0; by<3; by++) mac[by+3]=(SN >> ((2-by)*8)) & 0xFF;

  #endif

  #ifdef MAC_OK
    sprintf(teensyMac, "RTR1-MAC: %02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    Serial.println(teensyMac);
  #else
    Serial.println("RTR1-ERROR: could not get MAC");
  #endif
}
// 
//____________________________________ generic_UDP_Read _________________________________________________
//
void generic_UDP_Read(void)
{
  // if there's data available, read a packet
  int packetSize = Udp.parsePacket();
  if (packetSize) {
    Serial.print("RTR1-#2 Received packet of size from client ");
    Serial.println(packetSize);
    Serial.print("RTR1-From ");
    IPAddress remote = Udp.remoteIP();
    for (int i=0; i < 4; i++) {
      Serial.print(remote[i], DEC);
      if (i < 3) {
        Serial.print(".");
      }
    }
    Serial.print(", port ");
    Serial.println(Udp.remotePort());
      // read the packet into packetBufffer
    Udp.read(packetBuffer, sizeof(packetBuffer));
    Serial.println("RTR1-Contents:");
    Serial.println(packetBuffer);
  }    
    // send a reply to the IP address and port that sent us the packet we received
    Udp.beginPacket(Udp.remoteIP(), Udp.remotePort());
    Udp.write(ReplyBuffer);
    Udp.endPacket();
}

//____________________________________ Hamlib rotctld (TCP 4533) __________________________________
//
namespace {
constexpr size_t ROTCTLD_MAX_CLIENTS = 2;
constexpr size_t ROTCTLD_LINE_CAP = 128;

struct RotctldSlot {
    EthernetClient client;
    char line[ROTCTLD_LINE_CAP];
    size_t len = 0;
    bool overflow = false;
};

RotctldSlot rotctld_slots[ROTCTLD_MAX_CLIENTS];

bool rotctld_udp_owner_active(void) {
    if (enet_caller_known && (millis() - enet_caller_last_seen) >= ENET_CALLER_TIMEOUT_MS) {
        enet_caller_known = false;
    }
    return enet_caller_known;
}

float rotctld_cb_get_az(void) {
    return RotorAZ;
}

bool rotctld_cb_set_az(float az_deg) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    Serial.print("RTR1-rotctld P ");
    Serial.println(az_deg, 1);
    return rotor_goto_az(az_deg);
}

void rotctld_cb_stop(void) {
    Serial.println("RTR1-rotctld STOP");
    rotor_stop_all();
}

bool rotctld_cb_park(void) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    Serial.print("RTR1-rotctld PARK -> ");
    Serial.println(Preset[0], 1);
    return rotor_goto_az(Preset[0]);
}

const RotorRotctld::Callbacks kRotctldCallbacks = {
    rotctld_cb_get_az,
    rotctld_cb_set_az,
    rotctld_cb_stop,
    rotctld_cb_park,
};
}  // namespace

void rotctld_start(void) {
    const uint16_t port = rotor_features.rotctld_port ? rotor_features.rotctld_port : ROTCTLD_PORT;
    if (rotctld_started && rotctld_active_port == port) {
        return;
    }
    if (rotctld_started) {
        rotctld_stop();
    }
    rotctld_server.begin(port);
    rotctld_active_port = port;
    rotctld_started = true;
    Serial.print("RTR1-rotctld listening on TCP port ");
    Serial.println(port);
}

void rotctld_stop(void) {
    if (!rotctld_started) {
        return;
    }
    for (size_t i = 0; i < ROTCTLD_MAX_CLIENTS; ++i) {
        if (rotctld_slots[i].client) rotctld_slots[i].client.stop();
        rotctld_slots[i].len = 0;
        rotctld_slots[i].overflow = false;
    }
    rotctld_server.end();
    rotctld_started = false;
    rotctld_active_port = 0;
}

void rotctld_poll(void) {
    if (!rotctld_started) {
        return;
    }

    // Accept any pending TCP connection into a free slot (non-blocking).
    EthernetClient incoming = rotctld_server.accept();
    if (incoming) {
        bool placed = false;
        for (size_t i = 0; i < ROTCTLD_MAX_CLIENTS; ++i) {
            if (!rotctld_slots[i].client || !rotctld_slots[i].client.connected()) {
                if (rotctld_slots[i].client) {
                    rotctld_slots[i].client.stop();
                }
                rotctld_slots[i].client = std::move(incoming);
                rotctld_slots[i].len = 0;
                rotctld_slots[i].overflow = false;
                placed = true;
                break;
            }
        }
        if (!placed) {
            incoming.write("RPRT -1\n", 8);
            incoming.stop();
        }
    }

    // Drain available bytes from active slots without blocking.
    for (size_t i = 0; i < ROTCTLD_MAX_CLIENTS; ++i) {
        RotctldSlot &slot = rotctld_slots[i];
        if (!slot.client) {
            continue;
        }
        if (!slot.client.connected()) {
            slot.client.stop();
            slot.len = 0;
            slot.overflow = false;
            continue;
        }
        int budget = 128;
        while (slot.client.available() > 0 && budget-- > 0) {
            const int ch = slot.client.read();
            if (ch < 0) {
                break;
            }
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                if (slot.overflow) {
                    slot.client.write("RPRT -1\n", 8);
                } else if (slot.len > 0) {
                    slot.line[slot.len] = '\0';
                    char reply[128];
                    const RotorRotctld::Result res =
                        RotorRotctld::handle_line(slot.line, kRotctldCallbacks, reply, sizeof(reply));
                    if (res.response_len > 0) {
                        slot.client.write(reply, res.response_len);
                        slot.client.flush();
                    }
                    if (res.close_connection) {
                        slot.client.stop();
                        slot.len = 0;
                        slot.overflow = false;
                        break;
                    }
                }
                slot.len = 0;
                slot.overflow = false;
            } else if (slot.len + 1 < ROTCTLD_LINE_CAP) {
                slot.line[slot.len++] = (char)ch;
            } else {
                slot.overflow = true;
            }
        }
    }
}

//____________________________________ HTTP Web Server (TCP 80) ___________________________________
//
namespace {
constexpr size_t WEB_MAX_CLIENTS = 3;
constexpr size_t WEB_REQ_CAP = 160;
constexpr size_t WEB_BODY_CAP = 512;
constexpr unsigned long WEB_SLOT_TIMEOUT_MS = 2000;

struct WebSlot {
    EthernetClient client;
    char req_line[WEB_REQ_CAP];
    size_t req_len = 0;
    char hdr_line[160];
    size_t hdr_line_len = 0;
    char auth_val[144];
    bool has_auth = false;
    bool got_req_line = false;
    bool sending = false;
    char hdr_buf[256];
    size_t hdr_len = 0;
    size_t hdr_sent = 0;
    char body_buf[WEB_BODY_CAP];
    const char *body_ptr = nullptr;
    size_t body_len = 0;
    size_t body_sent = 0;
    unsigned long last_activity_ms = 0;

    void reset(void) {
        if (client) {
            client.stop();
        }
        req_len = 0;
        hdr_line_len = 0;
        auth_val[0] = '\0';
        has_auth = false;
        got_req_line = false;
        sending = false;
        hdr_len = 0;
        hdr_sent = 0;
        body_ptr = nullptr;
        body_len = 0;
        body_sent = 0;
        last_activity_ms = 0;
    }
};

WebSlot web_slots[WEB_MAX_CLIENTS];

bool web_rotctld_connected(void) {
    for (size_t i = 0; i < ROTCTLD_MAX_CLIENTS; ++i) {
        if (rotctld_slots[i].client && rotctld_slots[i].client.connected()) {
            return true;
        }
    }
    return false;
}

size_t web_cb_status_json(char *buf, size_t cap) {
    const unsigned long secs = millis() / 1000UL;
    const unsigned long days = secs / 86400UL;
    const unsigned long hrs = (secs % 86400UL) / 3600UL;
    const unsigned long mins = (secs % 3600UL) / 60UL;
    const unsigned long rem_s = secs % 60UL;
    char up[24];
    snprintf(up, sizeof(up), "%lud %02lu:%02lu:%02lu", days, hrs, mins, rem_s);

    const IPAddress ip = Ethernet.localIP();
    char ip_str[20];
    snprintf(ip_str, sizeof(ip_str), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);

    const char *dir_str = (MoveRotor == CW) ? "CW" : (MoveRotor == CCW) ? "CCW" : "IDLE";
    const char *spd_str = (MoveRotor == STOP) ? "IDLE"
                        : (last_motion_state == 1 || last_motion_state == 3) ? "FAST" : "SLOW";
    if (serial_proto_active && (millis() - serial_proto_last_cmd_ms) >= ENET_CALLER_TIMEOUT_MS) {
        serial_proto_active = false;
    }
    const char *ctrl_str = rotctld_udp_owner_active() ? "UDP"
                         : web_rotctld_connected() ? "ROTCTLD"
                         : serial_proto_active ? "SERIAL" : "WEB";
    const float taz_norm = (RotorTargetAZ > 360) ? (float)(RotorTargetAZ - 360) : (float)RotorTargetAZ;
    const bool interlock = !rotor_motion_allowed();

    const int n = snprintf(
        buf, cap,
        "{\"az\":%.2f,\"taz\":%.1f,\"raw\":%.1f,\"moving\":%s,"
        "\"dir\":\"%s\",\"speed\":\"%s\",\"counts\":%u,\"volts\":%.3f,"
        "\"cwLim\":%u,\"ccwLim\":%u,\"startPos\":%u,\"offset\":%d,\"stopBand\":%u,"
        "\"interlock\":%s,\"stalled\":%s,\"control\":\"%s\",\"ip\":\"%s\",\"uptime\":\"%s\","
        "\"mustChangePwd\":%s,"
        "\"presets\":[%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f]}",
        (double)RotorAZ, (double)taz_norm, (double)RotorAZ_raw,
        (MoveRotor != STOP) ? "true" : "false",
        dir_str, spd_str, (unsigned)RotorPosCounts, (double)RotorPosV,
        (unsigned)manual_limit_CW, (unsigned)manual_limit_CCW,
        (unsigned)RotorAZ_StartPos, (int)RotorAZ_Offset, (unsigned)Rotor_StopBand,
        interlock ? "true" : "false", rotor_stalled ? "true" : "false", ctrl_str, ip_str, up,
        (rotor_features.flags & RFPM_FeatureConfig::FEAT_PWD_CHANGED) ? "false" : "true",
        (double)Preset[1], (double)Preset[2], (double)Preset[3], (double)Preset[4],
        (double)Preset[5], (double)Preset[6], (double)Preset[7], (double)Preset[8]);
    if (n <= 0) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n >= cap ? cap - 1 : (size_t)n;
}

bool web_cb_goto_az(float az_deg) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    Serial.print("RTR1-web GOTO ");
    Serial.println(az_deg, 1);
    return rotor_goto_az(az_deg);
}

bool web_cb_jog_az(float delta_deg) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    float target = fmodf(RotorAZ + delta_deg, 360.0f);
    if (target < 0.0f) target += 360.0f;
    Serial.print("RTR1-web JOG -> ");
    Serial.println(target, 1);
    return rotor_goto_az(target);
}

bool web_cb_preset(uint8_t n) {
    if (rotctld_udp_owner_active() || n > 9) {
        return false;
    }
    Serial.print("RTR1-web PRESET ");
    Serial.print((unsigned)n);
    Serial.print(" -> ");
    Serial.println(Preset[n], 1);
    return rotor_goto_az(Preset[n]);
}

void web_cb_stop(void) {
    Serial.println("RTR1-web STOP");
    rotor_stop_all();
}

uint32_t rotor_web_auth_cooldown_until = 0;

bool web_cb_auth_configured() {
    return RFPM_FeatureConfig::is_auth_configured(rotor_features);
}

bool web_cb_auth_rate_limited() {
    return rotor_web_auth_cooldown_until != 0 &&
           static_cast<int32_t>(millis() - rotor_web_auth_cooldown_until) < 0;
}

bool web_cb_verify_auth(const char *auth_header) {
    return RFPM_FeatureConfig::verify_basic_auth(rotor_features, auth_header);
}

void web_cb_auth_failed() {
    rotor_web_auth_cooldown_until = millis() + 1000;
}

const RotorWebServer::Callbacks kWebCallbacks = {
    web_cb_status_json,
    web_cb_goto_az,
    web_cb_jog_az,
    web_cb_preset,
    web_cb_stop,
    nullptr,
    web_cb_auth_configured,
    web_cb_auth_rate_limited,
    web_cb_verify_auth,
    web_cb_auth_failed,
};

void web_prepare_response(WebSlot &slot) {
    slot.req_line[slot.req_len] = '\0';
    const RotorWebServer::Response res =
        RotorWebServer::handle_request_line(
            slot.req_line, kWebCallbacks, slot.body_buf, sizeof(slot.body_buf),
            slot.has_auth ? slot.auth_val : nullptr,
            nullptr, nullptr);
    if (res.use_index_html) {
        slot.body_ptr = ROTOR_INDEX_HTML;
        slot.body_len = strlen(ROTOR_INDEX_HTML);
    } else {
        slot.body_ptr = slot.body_buf;
        slot.body_len = res.body_len;
    }
    const char *www_auth = (res.status_code == 401)
        ? "WWW-Authenticate: Basic realm=\"K7MDL Rotator\"\r\n"
        : "";
    const int hlen = snprintf(
        slot.hdr_buf, sizeof(slot.hdr_buf),
        "HTTP/1.0 %d %s\r\n"
        "%s"
        "Content-Type: %s\r\n"
        "Content-Length: %u\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n",
        res.status_code, res.status_text, www_auth, res.content_type, (unsigned)slot.body_len);
    slot.hdr_len = (hlen > 0) ? ((size_t)hlen >= sizeof(slot.hdr_buf) ? sizeof(slot.hdr_buf) - 1 : (size_t)hlen) : 0;
    slot.hdr_sent = 0;
    slot.body_sent = 0;
    slot.sending = true;
}
}  // namespace

void web_server_start(void) {
    if (web_server_started) {
        return;
    }
    web_server.begin();
    web_server_started = true;
    Serial.print("RTR1-web server listening on HTTP port ");
    Serial.println(WEB_SERVER_PORT);
}

void web_server_stop(void) {
    if (!web_server_started) {
        return;
    }
    for (size_t i = 0; i < WEB_MAX_CLIENTS; ++i) {
        web_slots[i].reset();
    }
    web_server.end();
    web_server_started = false;
}

void rotor_apply_features(void) {
    if (enet_ready) {
        if (rotor_features.flags & RFPM_FeatureConfig::FEAT_ROTCTLD_ENABLE) {
            rotctld_start();
        } else {
            rotctld_stop();
        }
        if (rotor_features.flags & RFPM_FeatureConfig::FEAT_WEB_ENABLE) {
            web_server_start();
        } else {
            web_server_stop();
        }
    }
}

void web_server_poll(void) {
    if (!web_server_started) {
        return;
    }
    const unsigned long now = millis();

    // Accept pending HTTP connection into a free slot (non-blocking).
    EthernetClient incoming = web_server.accept();
    if (incoming) {
        bool placed = false;
        for (size_t i = 0; i < WEB_MAX_CLIENTS; ++i) {
            if (!web_slots[i].client || !web_slots[i].client.connected()) {
                web_slots[i].reset();
                web_slots[i].client = std::move(incoming);
                web_slots[i].last_activity_ms = now;
                placed = true;
                break;
            }
        }
        if (!placed) {
            incoming.stop();
        }
    }

    for (size_t i = 0; i < WEB_MAX_CLIENTS; ++i) {
        WebSlot &slot = web_slots[i];
        if (!slot.client) {
            continue;
        }
        if (!slot.client.connected() || (now - slot.last_activity_ms) >= WEB_SLOT_TIMEOUT_MS) {
            slot.reset();
            continue;
        }

        if (!slot.sending) {
            int budget = 256;
            while (slot.client.available() > 0 && budget-- > 0) {
                const int ch = slot.client.read();
                if (ch < 0) {
                    break;
                }
                slot.last_activity_ms = now;
                if (!slot.got_req_line) {
                    if (ch == '\r') {
                        continue;
                    }
                    if (ch == '\n') {
                        slot.got_req_line = true;
                        slot.hdr_line_len = 0;
                    } else if (slot.req_len + 1 < WEB_REQ_CAP) {
                        slot.req_line[slot.req_len++] = (char)ch;
                    }
                } else {
                    if (ch == '\r') {
                        continue;
                    }
                    if (ch == '\n') {
                        if (slot.hdr_line_len == 0) {
                            web_prepare_response(slot);
                            break;
                        }
                        slot.hdr_line[slot.hdr_line_len] = '\0';
                        if (strncasecmp(slot.hdr_line, "Authorization:", 14) == 0) {
                            const char *val = slot.hdr_line + 14;
                            while (*val == ' ' || *val == '\t') ++val;
                            snprintf(slot.auth_val, sizeof(slot.auth_val), "%s", val);
                            slot.has_auth = true;
                        }
                        slot.hdr_line_len = 0;
                    } else if (slot.hdr_line_len + 1 < sizeof(slot.hdr_line)) {
                        slot.hdr_line[slot.hdr_line_len++] = (char)ch;
                    }
                }
            }
        }

        if (slot.sending) {
            const int avail = slot.client.availableForWrite();
            if (avail > 0) {
                size_t budget = (size_t)avail;
                if (budget > 1024) budget = 1024;
                if (slot.hdr_sent < slot.hdr_len) {
                    size_t n = slot.hdr_len - slot.hdr_sent;
                    if (n > budget) n = budget;
                    const size_t w = slot.client.write(slot.hdr_buf + slot.hdr_sent, n);
                    slot.hdr_sent += w;
                    budget -= w;
                    slot.last_activity_ms = now;
                }
                if (slot.hdr_sent >= slot.hdr_len && slot.body_sent < slot.body_len && budget > 0) {
                    size_t n = slot.body_len - slot.body_sent;
                    if (n > budget) n = budget;
                    const size_t w = slot.client.write(slot.body_ptr + slot.body_sent, n);
                    slot.body_sent += w;
                    slot.last_activity_ms = now;
                }
                if (slot.hdr_sent >= slot.hdr_len && slot.body_sent >= slot.body_len) {
                    slot.client.flush();
                    slot.reset();
                }
            }
        }
    }
}

//____________________________ Dual Serial Protocol: GS232 + EasyComm II __________________________
//
namespace {
constexpr size_t SERIAL_PROTO_LINE_CAP = 128;
char serial_proto_line[SERIAL_PROTO_LINE_CAP];
size_t serial_proto_len = 0;
bool serial_proto_overflow = false;
char serial_proto_last_term = '\0';

float sp_cb_get_az(void) {
    return RotorAZ;
}

bool sp_cb_goto_az(float az_deg) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    serial_proto_active = true;
    serial_proto_last_cmd_ms = millis();
    Serial.print("RTR1-serial GOTO ");
    Serial.println(az_deg, 1);
    return rotor_goto_az(az_deg);
}

bool sp_cb_manual_ccw(void) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    serial_proto_active = true;
    serial_proto_last_cmd_ms = millis();
    Serial.println("RTR1-serial CCW");
    return rotor_manual_ccw();
}

bool sp_cb_manual_cw(void) {
    if (rotctld_udp_owner_active()) {
        return false;
    }
    serial_proto_active = true;
    serial_proto_last_cmd_ms = millis();
    Serial.println("RTR1-serial CW");
    return rotor_manual_cw();
}

void sp_cb_stop(void) {
    Serial.println("RTR1-serial STOP");
    rotor_stop_all();
}

const RotorSerialProto::Callbacks kSerialProtoCallbacks = {
    sp_cb_get_az,
    sp_cb_goto_az,
    sp_cb_manual_ccw,
    sp_cb_manual_cw,
    sp_cb_stop,
};
}  // namespace

void serial_proto_poll(void) {
    if (!(rotor_features.flags & RFPM_FeatureConfig::FEAT_SERIAL_PROTO_ENABLE)) {
        while (ROTOR_PROTO_SERIAL.available() > 0) (void)ROTOR_PROTO_SERIAL.read();
        serial_proto_len = 0;
        serial_proto_overflow = false;
        return;
    }
    int budget = 128;
    while (ROTOR_PROTO_SERIAL.available() > 0 && budget-- > 0) {
        const int ch = ROTOR_PROTO_SERIAL.read();
        if (ch < 0) {
            break;
        }
        if (ch == '\r' || ch == '\n') {
            // Swallow the \n half of a \r\n pair so a single command is not processed twice.
            if (ch == '\n' && serial_proto_last_term == '\r' && serial_proto_len == 0 && !serial_proto_overflow) {
                serial_proto_last_term = '\0';
                continue;
            }
            serial_proto_last_term = (char)ch;
            if (serial_proto_overflow) {
                ROTOR_PROTO_SERIAL.write("?>\r\n", 4);
            } else if (serial_proto_len > 0) {
                serial_proto_line[serial_proto_len] = '\0';
                char reply[128];
                const size_t n = RotorSerialProto::handle_line(
                    serial_proto_line, kSerialProtoCallbacks, reply, sizeof(reply));
                if (n > 0) {
                    ROTOR_PROTO_SERIAL.write(reply, n);
                }
            }
            serial_proto_len = 0;
            serial_proto_overflow = false;
        } else {
            serial_proto_last_term = '\0';
            if (serial_proto_len + 1 < SERIAL_PROTO_LINE_CAP) {
                serial_proto_line[serial_proto_len++] = (char)ch;
            } else {
                serial_proto_overflow = true;
            }
        }
    }
}

