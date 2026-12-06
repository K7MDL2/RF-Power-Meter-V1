/*
   Rotoator control functions, part of Rotor-Controller-UDP-Server
   
 This sketch receives UDP message commands from a client to turn a rotator and sends rotator position
 information back to the client.

January 2021
K7MDL

 This code is in the public domain.
 */
// 
//____________________________________ Rotor_commands _________________________________________________
//
    // parse the commands in packetBuffer (global string)for format of "cmd1","cmd2".  
    // Reply with "OK" in ReplyBuffer string (also global) for successful commands, "??" for no success or unknown requests
    //Rotor_commands(); 


/*   Yeasu Commands
B              - Report elevation
C              - Report azimuth
C2             - Report azimuth and elevation
S              - Stop all rotation
A              - Stop azimuth rotation
E              - Stop elevation rotation
L              - Rotate azimuth left (CCW)
R              - Rotate azimuth right (CW)
D              - Rotate elevation down
U              - Rotate elevation up
Mxxx           - Move to azimuth
Wxxx yyy       - Move to azimuth xxxx and elevation yyy
X1             - Change to azimuth rotation speed setting 1
X2             - Change to azimuth rotation speed setting 2
X3             - Change to azimuth rotation speed setting 3
X4             - Change to azimuth rotation speed setting 4
O              - Azimuth offset calibration
F              - Azimuth full scale calibration
O2             - Elevation offset calibration
F2             - Elevation full scale calibration
P36            - Switch to 360 degree mode
P45            - Switch to 450 degree mode
Z              - Toggle north / south centered mode
H              - Help
*/ 
void Rotor_commands(void)
{
  /*
    char cmd1;
    char cmd2;
    //packetBuffer;
    // get UDP commands for rotor movement and calibration, presets and manual limits 
    switch(cmd1)
    {
        // Select Yeasu commands
        case "C":
        case "S":
        case "A":
        case "L":
        case "R":
        case "M":  // Mxxx
        case "O":
        case "F":
        case "P36":
        case "Z":
        case "H":
        // custom commands
        case "\P":
        case "\Y":
        case "\?GAx":  //  \?GAx[x][x][.x][x]  - go to AZ xxx.x   Setup as \?GA in cmd1, heading in cmd2
        case "PR":   // go to preset # in cmd2        
        default:
        break;
    }
    */
}    
// 
//____________________________________ Rotor_state _________________________________________________
//
void Rotor_state(void)
{  
  if (DBG==1) Serial.print("RTR1-AZCnt:");
  if (DBG==1) rotor_position_counts();
  if (DBG==1) Serial.print(RotorPosCounts);

  if (DBG==1) Serial.print("RTR1- AZSt:");
  if (DBG==1) Serial.print(RotorAZ_StartPos);

  if (DBG==1) Serial.print("RTR1- AZOff:");
  if (DBG==1) Serial.print(RotorAZ_Offset);

  if (DBG==1) Serial.print(" AZV:");
  rotor_position_volts();
  if (DBG==1) Serial.print(RotorPosV);
    
  if (DBG==1) Serial.print(" MLimCW:");
  if (DBG==1) Serial.print( manual_limit_CW);

  if (DBG==1) Serial.print(" MLimCCW:");
  if (DBG==1) Serial.print( manual_limit_CCW);

  if (DBG==1) Serial.print(" AZRaw:");
  rotor_position_AZ();
  if (DBG==1) Serial.print(RotorAZ_raw);
  
  if (DBG==1) Serial.print(" AZTarg_raw:");
  if (DBG==1) Serial.print(RotorTargetAZ);

  if (DBG==1) Serial.print(" AZTarg:");
  if (RotorTargetAZ > 360) {
      if (DBG==1) Serial.print(RotorTargetAZ-360);
  }    
  else
      if (DBG==1) Serial.print(RotorTargetAZ);
  
  if (DBG==1) Serial.print(" AZ:");
  if (DBG==1) Serial.println(RotorAZ);

  // Stream the position at a steady rate: the control tick runs faster during movement
  // but the desktop display only needs ~10 updates/sec moving and 5/sec idle.
  static unsigned long status_time;
  if (millis() - status_time >= (unsigned long)((MoveRotor || MovetoPreset) ? 100 : 200))
  {
      status_time = millis();
      if (RotorTargetAZ > 360) sprintf((char *) tx_buffer, "RTR1: AZCts:%04d AZSt:%03d AZOff:%03d AZVDC:%1.3f CWLim:%03d CCWLim:%03d AZRaw:%03.1f AZTargRaw:%03d AZTarg:%03d AZPos:%03.1f", RotorPosCounts, RotorAZ_StartPos, RotorAZ_Offset, RotorPosV, manual_limit_CW, manual_limit_CCW, RotorAZ_raw, RotorTargetAZ, RotorTargetAZ-360, RotorAZ);
      else sprintf((char *) tx_buffer, "RTR1: AZCts:%04d AZSt:%03d AZOff:%03d AZVDC:%1.3f CWLim:%03d CCWLim:%03d AZRaw:%03.1f AZTargRaw:%03d AZTarg:%03d AZPos:%03.1f", RotorPosCounts, RotorAZ_StartPos, RotorAZ_Offset, RotorPosV, manual_limit_CW, manual_limit_CCW, RotorAZ_raw, RotorTargetAZ, RotorTargetAZ, RotorAZ);
      send_status();
  }
}
// 
//____________________________________ get_remote_cmd _________________________________________________
//
void get_remote_cmd()   // parser from wattmeter and Desktop app.  Modify to use Yeasu commands
{
    uint8_t cmd1 = 0;
    float cmd2 = 0;
    uint8_t cmd_str_len, i = 0, j = 0;
    char cmd_str[BUF_LEN] = {};

    cmd2 = 0;  // do something to remove compiler warning for unused variable
    if (rx_count >=0) 
    { 
        pSdata = (uint8_t *) strchr((char *) pSdata1, '\n');   // find string terminator position 
        if (pSdata) { 
            *pSdata = '\0';
            cmd_str_len = pSdata - pSdata1;                     
            strncpy(cmd_str, (char *) pSdata1, cmd_str_len);   // copy chars between p1 and the terminator
            pSdata1 += (cmd_str_len+1);  // reset ch pointer back to start of string for char parsing

            if (pSdata1 >= pSdata2 || cmd_str_len > BUF_LEN)  // if we have caught up to the end p2 then reset to beginning of buffer position.
                pSdata1 = pSdata2 = sdata;      

            if (strlen((char *) sdata) >= BUF_LEN-1) {
                //pSdata = sdata;
                sdata[0] = '\0';
                //printf("BUFFER OVERRRUN\n");
                //Serial_ClearRxBuffer();            
                return;
            }             
            // filter out unwanted characters             
            // Now we have a full comma delimited command string - validate and break it down           
            j = 0;
            for (i=0; (sdata[i] != ',') && (i <= cmd_str_len); i++) {
                if (isalnum(sdata[i]))
                    cmd_str[j++] = (sdata[i]);                 
            }
            cmd_str[j] = '\0';  
            //DBG_Serial.print("RTR1-> Meter ID  ");
            //DBG_Serial.println("%s\n",cmd_str);
            if (atoi(cmd_str) == METERID) {
                if (i < cmd_str_len) {
                    j = 0;
                    // Look for Msg_Type now
                    for (i +=1; (sdata[i] != ',') && (i <= cmd_str_len); i++) {   // i+1 to skip over the comma the var 'i' was left pointing at
                        cmd_str[j++] = sdata[i];                 
                    }
                    cmd_str[j] = '\0';
                    //printf(" Msg Type:  ");
                    //printf("%s",cmd_str);
                  
                    if (atoi(cmd_str) == 120)  {   // Vaidate this message type for commands.  120 = coammand, 170 is data output                              
                        j = 0;
                        if (i < cmd_str_len) {                               
                            for (i += 1; (sdata[i] != ',') && (i <= cmd_str_len); i++) {
                                cmd_str[j++] = sdata[i];
                            }  
                            cmd_str[j] = '\0';
                            //printf(" CMD1:  ");
                            //printf("%s",cmd_str);
                            cmd1 = atoi(cmd_str);
                        }
                        else 
                            cmd1 = 0;
                        
                        j = 0;
                        if (i < cmd_str_len) {                                                
                            for (i += 1; (sdata[i] != ',') && (i <= cmd_str_len); i++) {
                                cmd_str[j++] = sdata[i];                          
                            }
                            cmd_str[j] = '\0';
                            //printf(" CMD2:  ");
                            //printf("%s",cmd_str);
                            cmd2 = atof(cmd_str);
                        }
                        else 
                            cmd2 = 0.0;
                  
                        // Now do the commands     
                        // add code to limit variables received to allowed range
                        if (!rotor_motion_allowed() && cmd1 != 242) {
                            snprintf((char *)tx_buffer, sizeof(tx_buffer),
                                     "RTR1-ERROR - Recovery interlock active");
                            Serial.println((char *)tx_buffer);
                            send_status();
                            return;
                        }
                        if (cmd1 == 240) {   // Move rotor CCW
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MoveRotor = CCW; // valid options are CW, CCW or STOP
                            MovetoPreset = OFF;
                            RotorHasDestination = true;
                            RotorTargetAZ = cmd2;
                            allOff();  
                            delay(200); 
                            Serial.print("  Move CCW to ");    
                            Serial.println(RotorTargetAZ);                         
                            if (RotorTargetAZ < RotorAZ_StartPos)
                                RotorTargetAZ += 360;
                            rotor_stall_arm();
                            compute_rotor_move(); 
                        }
                        if (cmd1 == 230) {   // Move rotor CCW up to manual limit
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MoveRotor = CCW; // valid options are CW, CCW or STOP
                            MovetoPreset = OFF;
                            RotorHasDestination = false;
                            RotorTargetAZ = manual_limit_CCW;
                            allOff();  
                            delay(200); 
                            Serial.print("  Move CCW to ");    
                            Serial.println(RotorTargetAZ);                         
                            if (RotorTargetAZ < RotorAZ_StartPos)
                                RotorTargetAZ += 360;
                            rotor_stall_arm();
                            compute_rotor_move(); 
                        }
                        if (cmd1 == 241) {  // Move rotor CW
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MoveRotor = CW; // valid options are CW, CCW or STOP
                            MovetoPreset = OFF;
                            RotorHasDestination = true;
                            RotorTargetAZ = cmd2; 
                            allOff();  
                            delay(200);
                            Serial.print("  Move CW to ");   
                            Serial.println(RotorTargetAZ);                      
                            if (RotorTargetAZ < RotorAZ_StartPos)
                                RotorTargetAZ += 360; 
                            rotor_stall_arm();
                            compute_rotor_move();
                        }  
                        if (cmd1 == 231) {  // Move rotor CW up to manual limit
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MoveRotor = CW; // valid options are CW, CCW or STOP
                            MovetoPreset = OFF;
                            RotorHasDestination = false;
                            RotorTargetAZ = manual_limit_CW; 
                            allOff();  
                            delay(200);
                            Serial.print("  Move CW to ");   
                            Serial.println(RotorTargetAZ);                      
                            if (RotorTargetAZ < RotorAZ_StartPos)
                                RotorTargetAZ += 360; 
                            rotor_stall_arm();
                            compute_rotor_move();
                        }                      
                        if (cmd1 == 235) {   // Timed 1.5s manual bump (cmd2: 1=CW, 2=CCW), bypasses soft limits for end-stop recovery
                            const uint8_t dir = (cmd2 == 1) ? CW : (cmd2 == 2) ? CCW : STOP;
                            if (dir != STOP && rotor_motion_allowed()) {
                                MoveRotor = STOP;
                                MovetoPreset = OFF;
                                RotorHasDestination = false;
                                allOff();
                                rotor_bump_dir = dir;
                                rotor_bump_until_ms = millis() + RELAY_SETTLE_MS + 1500UL;
                                Serial.print("RTR1-BUMP 1.5s ");
                                Serial.println(dir == CW ? "CW" : "CCW");
                            }
                        }
                        if (cmd1 == 242) {  // STOP rotor
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MoveRotor = STOP; // valid options are CW, CCW or STOP
                            MovetoPreset = OFF;
                            Serial.println("  STOP ROTOR");
                            allOff();
                        }
                        if (cmd1 == 254) {   // Move to Preset heading (number 0 to 9)
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            MovetoPreset = ON; // valid options are CW, CCW or STOP 
                            RotorHasDestination = true;
                            constrain((uint8_t)cmd2, 0, 9); 
                            RotorTargetAZ = Preset[(uint8_t)cmd2];
                            Serial.print("  Move to Preset #");
                            Serial.print((uint8_t) cmd2);
                            Serial.print(" at "); 
                            Serial.println(RotorTargetAZ);   
                            if (RotorTargetAZ < RotorAZ_StartPos)
                                RotorTargetAZ += 360;
                            allOff();
                            delay(200);
                            rotor_stall_arm();
                            compute_rotor_move();
                        }
                        if (cmd1 == 252) {     // Report Rotor Position
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                                                    
                            Serial.print("  Current Rotor Position is ");                            
                            Serial.println((uint8_t) RotorAZ);
                            sprintf((char*) tx_buffer, "RTR1-%.2f", RotorAZ);                     
                            enet_write(tx_buffer, 1);
                        } 
                        if (cmd1 == 244) {    // Calibrate Rotor analog voltage full CCW
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);
                            Serial.print("  Manually Set Rotor Full CCW counts = ");
                            Serial.println(cmd2);
                            map_pos_low_Counts = cmd2;
                            set_EE_Vars();
                        }
                        if (cmd1 == 245) {    // Calibrate Rotor analog voltage full CW
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print(" Manually Set Rotor Full CW ADC Counts = "); 
                            Serial.println(cmd2);
                            map_pos_high_Counts = cmd2;
                            set_EE_Vars();
                        }  
                        if (cmd1 == 246) { 
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set Manual Limit CW = ");
                            Serial.println(cmd2);
                            manual_limit_CW = cmd2;
                            set_EE_Vars();
                        }
                        if (cmd1 == 247) {
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set Manual Limit CCW =  ");
                            Serial.println(cmd2);
                            manual_limit_CCW = cmd2;
                            set_EE_Vars();
                        } 
                        if (cmd1 == 248) {
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set RotorAZ_StartPos = ");
                            Serial.println(cmd2);
                            RotorAZ_StartPos  = cmd2;
                            set_EE_Vars();
                        } 
                        if (cmd1 == 249) {   // Set the stall detection distance it must travel within the timeout period
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set STALL_DETECT_DISTANCE = ");
                            Serial.println(cmd2);
                            STALL_DETECT_DISTANCE = cmd2;
                            set_EE_Vars(); // Store byte into EEPROM                                            
                        } 
                        if (cmd1 == 250) {      // Set the stall detection timeout period
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set STALL_TIMEOUT = ");
                            Serial.println(cmd2);
                            STALL_TIMEOUT = cmd2 * 1000;  // convert sec to ms
                            set_EE_Vars(); // Store high and low bytes into EEPROM
                        } 
                        if (cmd1 == 251) {   // Set the Rotor Stopband - allows a small window for deciding when to stop rotation
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set Rotor_StopBand = ");
                            Serial.println(cmd2);
                            Rotor_StopBand = cmd2;
                            set_EE_Vars(); // Store byte into EEPROM                             
                        } 
                        if (cmd1 == 239) {   // Set the Rotor Offset
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set RotorAZ_Offset = ");
                            Serial.println(cmd2);
                            RotorAZ_Offset = cmd2;
                            set_EE_Vars(); // Store byte into EEPROM                             
                        } 
                        if (cmd1 == 139) {   // Reset to default settings on next reboot
                            Serial.print("RTR1-Cmd1=");
                            Serial.print(cmd1);                            
                            Serial.print("  Set Rotor_StopBand = ");
                            Serial.println(cmd2);
                            if (cmd2 == 'R'
#ifdef RFPM_ROTATOR_FILE_CONFIG
                                || strcmp(cmd_str, "R") == 0
#endif
                            ) {
#ifdef RFPM_ROTATOR_FILE_CONFIG
                                if (!rotor_save_file_config(rotor_factory_image)) return;
#else
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
                                if (!rotor_eeprom_gate.write([] {
                                    rotor_eeprom.write(0, 'R');
                                    return true;
                                })) {
                                    rotor_eeprom_write_rejected();
                                    return;
                                }
#else
                                rotor_eeprom.write(0, 'R');   // make it not a 'G'.  'G' means EEPROM has been programmed. Anything else forces an overwite.
#endif
#endif
                            }
                            delay(5);
                            //resetFunc();  // now reset so it can test for the 'G' at startup
                            reboot();
                        } 

                        //
                        // New commands here
                        // --------------------- insert ---------------
                        //
                   } // end of msg_type 120                                      
                } // end of msg_type length check
            } // end of meter ID OK    
        } // end of \n found
    } //end rx_count not 0
} // end get_remote_cmd function                       
// 
//____________________________________ stall_detect _________________________________________________
//
float rotor_unclamped_az(void)
{
    const float span = (float)((int32_t)map_pos_high_Counts - (int32_t)map_pos_low_Counts);
    if (fabsf(span) < 1.0f) return RotorAZ_raw;
    return 360.0f * (float)((int32_t)RotorPosCounts_raw - (int32_t)map_pos_low_Counts) / span;
}

void rotor_stall_arm(void)
{
    stall_detect_timer = millis();
    RotorAZ_raw_last = rotor_unclamped_az();
    rotor_stalled = false;
}

void stall_detect(void)
{
    // Track unclamped pot degrees so motion starting slightly beyond map_pos_low/high_Counts
    // still resets the stall timer before entering the clamped [0..359.6] display range.
    if (!MoveRotor && !MovetoPreset)
        return;
    const float cur_az = rotor_unclamped_az();
    if (DBG==3)
    {
        Serial.print("RTR1-Reset Stall Detector elapsed time =");
        Serial.println(cur_az - RotorAZ_raw_last);
    }
    if (fabsf(cur_az - RotorAZ_raw_last) >= (float)STALL_DETECT_DISTANCE)
    {
        RotorAZ_raw_last = cur_az;
        stall_detect_timer = millis();
        if (DBG==3) Serial.println("RTR1-Reset Stall Detector Timer");
    }
    else if (millis() - stall_detect_timer > STALL_TIMEOUT)
    {
        if (DBG==3)
        {
            Serial.print("RTR1-Timer now at ");
            Serial.println(millis() - stall_detect_timer);
        }
        MoveRotor = STOP;
        MovetoPreset = OFF;
        rotor_stalled = true;
        allOff();        
        sprintf((char *)tx_buffer, "\nRTR1-ERROR - Stall Detect Timer Expired, All Off! Timer= %lu\n", (unsigned long)STALL_TIMEOUT);
        send_status();
    }
}
// 
//____________________________________ rotor_stop_all / rotor_goto_az _________________________________
//
void rotor_stop_all(void)
{
  MoveRotor = STOP;
  MovetoPreset = OFF;
  RotorHasDestination = false;
  allOff();
}

// Unified absolute-azimuth move helper for external protocols (rotctld, GS232, EasyComm).
// Normalizes/unwraps target_deg [0..360) around RotorAZ_StartPos, enforces manual limits and
// recovery interlock, and uses the non-blocking relay_settle_time deadtime + RotorSpeedControl.
bool rotor_goto_az(float target_deg)
{
  if (!rotor_motion_allowed())
      return false;

  float unwrapped = target_deg;
  if (unwrapped < (float)RotorAZ_StartPos)
      unwrapped += 360.0f;

  float man_lim_tmp_CW = (float)manual_limit_CW;
  if (man_lim_tmp_CW < (float)RotorAZ_StartPos)
      man_lim_tmp_CW += 360.0f;
  float man_lim_tmp_CCW = (float)manual_limit_CCW;
  if (man_lim_tmp_CCW < (float)RotorAZ_StartPos)
      man_lim_tmp_CCW += 360.0f;

  if (unwrapped < man_lim_tmp_CCW || unwrapped > man_lim_tmp_CW)
      return false;

  if (fabsf(unwrapped - RotorAZ_raw) <= (float)Rotor_StopBand)
  {
      rotor_stop_all();
      return true;
  }

  MoveRotor = (unwrapped > RotorAZ_raw) ? CW : CCW;
  MovetoPreset = OFF;
  RotorHasDestination = true;
  RotorTargetAZ = (uint16_t)lroundf(unwrapped);
  allOff();
  rotor_stall_arm();
  compute_rotor_move();
  return true;
}

bool rotor_manual_ccw(void)
{
  if (!rotor_motion_allowed())
      return false;
  MoveRotor = CCW;
  MovetoPreset = OFF;
  RotorHasDestination = false;
  RotorTargetAZ = manual_limit_CCW;
  if (RotorTargetAZ < RotorAZ_StartPos)
      RotorTargetAZ += 360;
  allOff();
  rotor_stall_arm();
  compute_rotor_move();
  return true;
}

bool rotor_manual_cw(void)
{
  if (!rotor_motion_allowed())
      return false;
  MoveRotor = CW;
  MovetoPreset = OFF;
  RotorHasDestination = false;
  RotorTargetAZ = manual_limit_CW;
  if (RotorTargetAZ < RotorAZ_StartPos)
      RotorTargetAZ += 360;
  allOff();
  rotor_stall_arm();
  compute_rotor_move();
  return true;
}

//____________________________________ compute_rotor_move _________________________________________________
//   
// compute what direction needed to take to avoid hard and manual limits.
// This is non-blocking.  Use stall_detect_timer().
void compute_rotor_move(void)
{ 
  float man_lim_tmp_CW;
  float man_lim_tmp_CCW;

  man_lim_tmp_CW = manual_limit_CW;
  if (man_lim_tmp_CW < RotorAZ_StartPos)
      man_lim_tmp_CW += 360;
  man_lim_tmp_CCW = manual_limit_CCW;
  if (man_lim_tmp_CCW < RotorAZ_StartPos)
      man_lim_tmp_CCW += 360;
      
  if (MoveRotor)  // for manual movement commands
  {    
      if (MoveRotor == CW)    
          move_CW();
      if (MoveRotor == CCW)
          move_CCW();
      if (MoveRotor == STOP)
      {
          MovetoPreset = OFF;
          allOff();      
          sprintf((char*) tx_buffer, "RTR1-All OFF Called");
          send_status();
      }
  }
  else if (MovetoPreset) // for preset or MoveTo commands where we need to decide which direction
  {                      //    to turn relative to where we are and dead zones blocking path there.
      if (fabsf((float)RotorTargetAZ - RotorAZ_raw) <= (float)Rotor_StopBand)
      {
          allOff();
          MovetoPreset = OFF;
          MoveRotor = STOP;
          sprintf((char*) tx_buffer, "RTR1-Destination Reached");
          send_status();
          return;
      }
      // Start with computing dead zone and adjust target to not go into any dead zone      
      if ((RotorTargetAZ > RotorAZ_raw) && (fabsf((float)RotorTargetAZ - RotorAZ_raw) > (float)Rotor_StopBand))
      {   // Test for CW move to target possible   
          if (DBG == 4) Serial.print("RTR1-Requested Move to Preset CW");
          if (DBG == 4) Serial.print(" - Manual Limit CW is ");    
          if (DBG == 4) Serial.print(manual_limit_CW); 
          if (DBG == 4) Serial.print(" - Manual Limit CCW is ");    
          if (DBG == 4) Serial.print(manual_limit_CCW);
          if (DBG == 4) Serial.print(" - RotorAZ raw is ");    
          if (DBG == 4) Serial.println(RotorAZ_raw);    
          // Allow CW motion whenever target is within CW limit (including escaping from <= CCW limit)
          if (RotorTargetAZ <= man_lim_tmp_CW && RotorTargetAZ <= (RotorAZ_StartPos + 360))
          {
              if (DBG == 4) Serial.println("RTR1- Moving to Preset CW");
              MoveRotor = CW;
              MovetoPreset = OFF;
              move_CW();
          }
          else
          {
              sprintf((char*) tx_buffer, "RTR1-Target outside CW limits, movement not allowed");
              send_status();
              MovetoPreset = OFF;
          }
      }        
      else
      {
          if (DBG == 4) Serial.print("RTR1-Requested Move to Preset CCW");  
          if (DBG == 4) Serial.print(" - Manual Limit CCW is ");    
          if (DBG == 4) Serial.print(manual_limit_CCW);
          if (DBG == 4) Serial.print(" - RotorAZ raw is ");    
          if (DBG == 4) Serial.println(RotorAZ_raw);       
          // Allow CCW motion whenever target is within CCW limit (including escaping from >= CW limit)
          if (RotorTargetAZ >= man_lim_tmp_CCW && RotorTargetAZ >= RotorAZ_StartPos)
          {    
              if (DBG == 4) Serial.println("RTR1-Moving to Preset CCW");
              MoveRotor = CCW;
              MovetoPreset = OFF;
              move_CCW();
          }
          else
          {              
              sprintf((char*) tx_buffer, "RTR1-Target outside CCW limits, movement not allowed");
              send_status();
              MovetoPreset = OFF;
          }
      }
  }
  else
      MovetoPreset = OFF;    
}
// 
//____________________________________ move_CW _________________________________________________
//
void move_CW(void)
{   
    float man_lim_tmp;

    man_lim_tmp = manual_limit_CW;
    if ( man_lim_tmp < RotorAZ_StartPos)
        man_lim_tmp += 360;
        
    if (RotorAZ_raw >= RotorTargetAZ)
    {
        MoveRotor = STOP;       // end the move so the status is sent once and the stall detector disarms
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-Destination Reached");
        send_status();
    }
    else if (RotorAZ_raw > man_lim_tmp)
    {
        MoveRotor = STOP;
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-CW Manual limit reached! %d", manual_limit_CW);
        send_status();
    }
    else if (RotorAZ_raw >= (float)(RotorAZ_StartPos + 360) - (float)Rotor_StopBand)
    {
        MoveRotor = STOP;
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-AZ Motion Stopped ");
        send_status();
    }
    else
    {
        if (!rotor_relays_ready()) return;
        const float remaining_target = (float)RotorTargetAZ - RotorAZ_raw;
        const float remaining_limit = man_lim_tmp - RotorAZ_raw;
        const auto speed = rotor_speed.update(
            RotorAZ_raw, millis(), remaining_target, remaining_limit,
            RotorHasDestination, (float)SlowdownDegrees);
        if (speed == RotorSpeedControl::Speed::Slow)
        {
            rightSlow();
            if (last_motion_state != 2)   // announce state changes only; position streams separately
            {
                last_motion_state = 2;
                sprintf((char*) tx_buffer, "RTR1-Moving CW SLOW ");
                send_status();
            }
        }
        else
        {
            rightFast();
            if (last_motion_state != 1)
            {
                last_motion_state = 1;
                stall_detect_timer = millis();  // give FAST full breakaway window after 3s SLOW ramp
                sprintf((char*) tx_buffer, "RTR1-Moving CW FAST ");
                send_status();
            }
        }
    }
}
// 
//____________________________________ move_CCW _________________________________________________
//
void move_CCW(void)
{
    float man_lim_tmp;
    
    man_lim_tmp = manual_limit_CCW;
    if ( man_lim_tmp < RotorAZ_StartPos)
        man_lim_tmp += 360;
        
    if (RotorAZ_raw <= RotorTargetAZ)
    {
        MoveRotor = STOP;       // end the move so the status is sent once and the stall detector disarms
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-Destination Reached");
        send_status();
    }
    else if (RotorAZ_raw < man_lim_tmp) 
    {
        MoveRotor = STOP;
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-CCW Manual limit reached! %d", manual_limit_CCW);
        send_status();
    }
    else if (RotorAZ_raw <= (float)RotorAZ_StartPos + (float)Rotor_StopBand)
    {
        MoveRotor = STOP;
        MovetoPreset = OFF;
        allOff();
        sprintf((char*) tx_buffer, "RTR1-AZ Motion Stopped");
        send_status();
    }
    else
    {
        if (!rotor_relays_ready()) return;
        const float remaining_target = RotorAZ_raw - (float)RotorTargetAZ;
        const float remaining_limit = RotorAZ_raw - man_lim_tmp;
        const auto speed = rotor_speed.update(
            RotorAZ_raw, millis(), remaining_target, remaining_limit,
            RotorHasDestination, (float)SlowdownDegrees);
        if (speed == RotorSpeedControl::Speed::Slow)
        {
            leftSlow();
            if (last_motion_state != 4)   // announce state changes only; position streams separately
            {
                last_motion_state = 4;
                sprintf((char*) tx_buffer, "RTR1-Moving CCW SLOW");
                send_status();
            }
        }
        else
        {
            leftFast();
            if (last_motion_state != 3)
            {
                last_motion_state = 3;
                stall_detect_timer = millis();  // give FAST full breakaway window after 3s SLOW ramp
                sprintf((char*) tx_buffer, "RTR1-Moving CCW FAST");
                send_status();
            }
        }
    }
}
// 
//____________________________________ rotor_ac_power_on _________________________________________________
//
void rotor_ac_power_on(void)
{
  if (!rotor_motion_allowed()) return;
  // Energize the motor transformer before engaging direction relays. Only block for the
  // settle time when the AC was actually off: the move functions re-run every control
  // tick during motion and must not stall the loop (stall detect, UDP STOP) each pass.
  if (!digitalRead(ROTOR_AC_POWER_PIN))
  {
      digitalWrite(ROTOR_AC_POWER_PIN, 1);
      delay(100);
  }
}

uint8_t rotor_relays_ready(void)
{
  // Break-before-make deadtime: no motion relay may re-engage within RELAY_SETTLE_MS of
  // an allOff(). Callers skip their relay writes when not ready; the next tick retries,
  // so rapid control-loop decisions cannot chatter the relays.
  return rotor_motion_allowed() && (millis() - relay_settle_time) >= RELAY_SETTLE_MS;
}
//
//____________________________________ leftFast _________________________________________________
//
void leftFast(void)
{
  if (!rotor_relays_ready()) return;   // break-before-make deadtime after allOff()
  rotor_ac_power_on();
  digitalWrite(LEFT_FAST_PIN, 0);
  digitalWrite(LEFT_SLOW_PIN, 1);
  digitalWrite(RIGHT_FAST_PIN, 1);
  digitalWrite(RIGHT_SLOW_PIN, 1);
  if(DBG==1) Serial.println("RTR1-AC On, Turn LEFT FAST, Pin 1 On");
  digitalWrite(LED, OFF);
  send_pin_Status();
}
// 
//____________________________________ leftSlow _________________________________________________
//
void leftSlow(void)
{
  if (!rotor_relays_ready()) return;   // break-before-make deadtime after allOff()
  rotor_ac_power_on();
  digitalWrite(LEFT_FAST_PIN, 1);
  digitalWrite(LEFT_SLOW_PIN, 0);
  digitalWrite(RIGHT_FAST_PIN, 1);
  digitalWrite(RIGHT_SLOW_PIN, 1);
  if(DBG==1)Serial.println("RTR1-AC On, Turn LEFT SLOW, Pin 2 On");
  digitalWrite(LED, ON);
  send_pin_Status(); 
}
// 
//____________________________________ rightFast _________________________________________________
//
void rightFast(void)
{
  if (!rotor_relays_ready()) return;   // break-before-make deadtime after allOff()
  rotor_ac_power_on();
  digitalWrite(LEFT_FAST_PIN, 1);
  digitalWrite(LEFT_SLOW_PIN, 1);
  digitalWrite(RIGHT_FAST_PIN, 0);
  digitalWrite(RIGHT_SLOW_PIN, 1);
  if(DBG==1) Serial.println("RTR1-AC On, Turn RIGHT FAST, Pin 3 On");
  digitalWrite(LED, OFF);
  send_pin_Status();
}
// 
//____________________________________ rightSlow _________________________________________________
//
void rightSlow(void)
{
  if (!rotor_relays_ready()) return;   // break-before-make deadtime after allOff()
  rotor_ac_power_on();
  digitalWrite(LEFT_FAST_PIN, 1);
  digitalWrite(LEFT_SLOW_PIN, 1);
  digitalWrite(RIGHT_FAST_PIN, 1);
  digitalWrite(RIGHT_SLOW_PIN, 0);
  if(DBG==1) Serial.println("RTR1-AC On, Turn RIGHT SLOW, Pin 4 On");
  digitalWrite(LED, ON);
  send_pin_Status();
}
// 
//____________________________________ allOff _________________________________________________
//
void allOff(void)
{
  digitalWrite(ROTOR_AC_POWER_PIN, 0);
  digitalWrite(LEFT_FAST_PIN, 1);
  digitalWrite(LEFT_SLOW_PIN, 1);
  digitalWrite(RIGHT_FAST_PIN, 1);
  digitalWrite(RIGHT_SLOW_PIN, 1);
  rotor_bump_dir = STOP;
  rotor_bump_until_ms = 0;
  last_motion_state = 0;   // next movement announces its state again
  rotor_speed.reset();     // reset active ramp phase; keep learned RAM speeds
  relay_settle_time = millis();   // start the break-before-make deadtime
  if(DBG==1) Serial.println("RTR1-All Off");
  digitalWrite(LED, OFF);
  send_pin_Status();
  delay(50);
}
// 
//____________________________________ send_pin_Status _________________________________________________
//
void send_pin_Status(void)
{
    if(DBG==1)
    {
      Serial.print("RTR1-AC Power=");
      Serial.print(digitalRead(ROTOR_AC_POWER_PIN));
      Serial.print("  Left Fast=");
      Serial.print(digitalRead(LEFT_FAST_PIN));
      Serial.print("  Left Slow=");
      Serial.print(digitalRead(LEFT_SLOW_PIN));
      Serial.print("  Right Fast=");
      Serial.print(digitalRead(RIGHT_FAST_PIN));
      Serial.print("  Right Slow=");
      Serial.println(digitalRead(RIGHT_SLOW_PIN));        
   }
}
// 
//____________________________________ init_relay_state _________________________________________________
//
void init_relay_state(void)
{
  if(DBG==1) Serial.println("RTR1-Initializing relay driver state");
  pinMode(ROTOR_AC_POWER_PIN, OUTPUT);
  digitalWrite(ROTOR_AC_POWER_PIN, 0);
  pinMode(LEFT_FAST_PIN, OUTPUT);
  digitalWrite(LEFT_FAST_PIN, 1);
  pinMode(LEFT_SLOW_PIN, OUTPUT);
  digitalWrite(LEFT_SLOW_PIN, 1);
  pinMode(RIGHT_FAST_PIN, OUTPUT);
  digitalWrite(RIGHT_FAST_PIN, 1);
  pinMode(RIGHT_SLOW_PIN, OUTPUT);
  digitalWrite(RIGHT_SLOW_PIN, 1);
  if(DBG) Serial.println("RTR1-Completed relay driver port config");
  send_pin_Status();
  delay(100);   // relay drop-out settle; was 1000ms which only slowed boot
}
// 
//____________________________________ stress_test_relays _________________________________________________
//
void stress_test_relays(void)
{
    // Test section to operate the rotator control relays and turn on the motor transfomer 24VAC.
    digitalWrite(LED, ON);
   
    leftFast();
    delay(400);
    
    allOff();
    delay(200);
    
    leftSlow();
    delay(400);
  
    allOff();
    delay(200);
    
    rightFast();
    delay(400);
    
    allOff();
    delay(200);
    
    rightSlow();
    delay(400);
  
    allOff();
    delay(500);
}
// 
//____________________________________ set_pins _________________________________________________
//
void set_pins(void)
{
    pinMode(LED, OUTPUT);
    digitalWrite(LED, OFF);
#if defined(RFPM_ROTATOR_RECOVERY_INTERLOCK) || defined(RFPM_ROTATOR_FILE_CONFIG)
    // Teensy digitalWrite() on an input changes its pull resistor, not its output latch.
    digitalWriteFast(ROTOR_AC_POWER_PIN, 0);
    digitalWriteFast(LEFT_FAST_PIN, 1);
    digitalWriteFast(LEFT_SLOW_PIN, 1);
    digitalWriteFast(RIGHT_FAST_PIN, 1);
    digitalWriteFast(RIGHT_SLOW_PIN, 1);
    pinMode(ROTOR_AC_POWER_PIN, OUTPUT);
    pinMode(LEFT_FAST_PIN, OUTPUT);
    pinMode(LEFT_SLOW_PIN, OUTPUT);
    pinMode(RIGHT_FAST_PIN, OUTPUT);
    pinMode(RIGHT_SLOW_PIN, OUTPUT);
#else
    pinMode(ROTOR_AC_POWER_PIN, INPUT);
    pinMode(LEFT_FAST_PIN, INPUT);
    pinMode(LEFT_SLOW_PIN, INPUT);
    pinMode(RIGHT_FAST_PIN, INPUT);
    pinMode(RIGHT_SLOW_PIN, INPUT);
#endif
    pinMode(ROTOR_ANALOG_AZ_PIN, INPUT);
    // short LED blink to signal startup; was 3 x 500ms which only slowed boot
    digitalWrite(LED, ON);
    delay(100);
    digitalWrite(LED, OFF);
    delay(100);
    digitalWrite(LED, ON);
    delay(100);
}

void set_EE_Vars(void)
{
#ifdef RFPM_ROTATOR_FILE_CONFIG
    uint8_t candidate[sizeof rotor_config_image];
    memcpy(candidate, rotor_config_image, sizeof candidate);
    rotor_encode_config(candidate);
    rotor_save_file_config(candidate);
#else
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
    if (!rotor_eeprom_gate.write([] {
#endif
    rotor_eeprom.put(2, map_pos_low_Counts); // Store high and low bytes into EEPROM
    rotor_eeprom.put(4, map_pos_high_Counts); // Store high and low bytes into EEPROM
    rotor_eeprom.put(6, manual_limit_CW); // Store high and low bytes into EEPROM
    rotor_eeprom.put(8, manual_limit_CCW); // Store high and low bytes into EEPROM
    rotor_eeprom.put(10, RotorAZ_StartPos); // Store high and low bytes into EEPROM
    rotor_eeprom.put(12, STALL_DETECT_DISTANCE); // Store byte into EEPROM
    rotor_eeprom.put(13, STALL_TIMEOUT); // Store high and low bytes into EEPROM
    rotor_eeprom.put(15, Rotor_StopBand); // Store byte into EEPROM
    rotor_eeprom.put(16, RotorAZ_Offset); // Store high and low bytes into EEPROM
#ifdef RFPM_ROTATOR_RECOVERY_INTERLOCK
        return true;
    }))
        rotor_eeprom_write_rejected();
#endif
#endif
}
void get_EE_Vars(void)
{
#ifdef RFPM_ROTATOR_FILE_CONFIG
    rotor_apply_config(rotor_config_image);
#else
    EEPROM.get(2, map_pos_low_Counts); // Store high and low bytes into EEPROM
    EEPROM.get(4, map_pos_high_Counts); // Store high and low bytes into EEPROM                
    EEPROM.get(6, manual_limit_CW); // Store high and low bytes into EEPROM                
    EEPROM.get(8, manual_limit_CCW); // Store high and low bytes into EEPROM                
    EEPROM.get(10, RotorAZ_StartPos); // Store high and low bytes into EEPROM                
    EEPROM.get(12, STALL_DETECT_DISTANCE); // Store byte into EEPROM                                            
    EEPROM.get(13, STALL_TIMEOUT); // Store high and low bytes into EEPROM                
    EEPROM.get(15, Rotor_StopBand); // Store byte into EEPROM 
    EEPROM.get(16, RotorAZ_Offset); // Store high and low bytes into EEPROM 
#endif
    
}
