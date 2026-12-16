#!/usr/bin/env python3
# pyRFPowerMeter.py

from threading import Thread, Timer
from typing import Dict, Optional, Tuple
import time
import math
import socket
import select
import queue
import sys
import os
import json
import debug_output
from window_position import read_window_position, remember_window_position, save_window_position

debug_log = debug_output.DebugOutput()
debug_log.install()
if debug_output.hide_owned_windows_console() or sys.__stderr__ is None:
    debug_output.report_unhandled_exceptions()

import serial
import serial.tools.list_ports as cports
import tkinter as tk
import tkinter.font as tkFont
from tkinter import FALSE
from tkinter import TRUE
from tkinter import Listbox
from tkinter import SINGLE
from tkinter import END
from tkinter import Scrollbar
from tkinter import VERTICAL
from tkinter import BOTH
from tkinter import OUTSIDE
from tkinter import Menu
from tkinter import StringVar
from tkinter import IntVar
from tkinter import LEFT
from tkinter import RIGHT
from tkinter import ttk
from tkinter.messagebox import showinfo
#from tkinter import *
from tkinter.filedialog import askopenfilename, asksaveasfilename
import sys, threading
thread_names = {t.ident: t.name for t in threading.enumerate()}

#for thread_id, frame in sys._current_frames().iteritems():
#   print("Thread %s:" % thread_names.get(thread_id, thread_id))
#   traceback.print_stack(frame)
#    print()

print('__file__={0:<35} | __name__={1:<20} | __package__={2:<20}'.format(__file__,__name__,str(__package__)))

import wsjtx_packets as pywsjtx
import simple_server
import rotator_backup_gui
import rotator_config_editor
import device_features
import meter_backup_gui
import eeprom_backup_gui
import legacy_meter_backup
import meter_protocol
import meter_panel
import meter_session
import station_profiles
import tkinter.messagebox
import tkinter.simpledialog
import socket

PowerMeterVersionNum = "3.2.4"
version_string = "RF Wattmeter Remote\nby K7MDL\nV3.2.4 December 15, 2026"
# pyRFPowerMeter  January 30, 2021
# Author: M. Lewis K7MDL
#
#   Companion Desktop app to montor and control the Arduino or PSoC5 version of the RF Wattmeter.
#
#   See project details on these websites
#   Github Wiki: https://github.com/K7MDL2/RF-Power-Meter-V1/wiki
#   GitHUb project Readme: https://github.com/K7MDL2/RF-Power-Meter-V1
#   K7MDL web site  - PSoC5 version: https://k7mdl2.wixsite.com/k7mdl/rf-wattmeter-on-psoc5lp
#                   - Arduino Version: https://k7mdl2.wixsite.com/k7mdl/arduino-rf-remote-wattmeter
#
#   Works with either the Arduino or PSoC5 versions of RF Wattmeter/Band Decoder/Rotator Controller.  One version may have newer features then teh other but generally this program will
#       be backward compatible anbd new commands will be ignored if not supported.    
#
#   There are some PSoC5 programmable hardware features (digital Mux/deMux and voltage controlled GPIO 
#       port) used to switch the Nextion display (if used) between the CPU and a USB serial line
#       to allow remote upload to the Nextion.  On some hardware builds I used a 4 port USB hub
#       with onboard USB USART TTL converter which is at 3.3V since it was meant for a Raspberry
#       Pi Zero.  
#
#   USB Port usage:
#       Main CPU serial connection to a desktop app (not required if using a local display - helpful for calibration from a PC app like this app)
#       Nextion Programming (only needed if the display is used - can use a temporary connection with a USB UART TTL converter)
#       KitProg programming/debugging board for main CPU (only needed for initial programming or firmware updates later)
#
#   Ethernet usage:
#       This app now supports UDP communication with the RF Meter/band decoder as an alternative the USB Serial (only one used at a time).
#       Configure the reserved meter IP and device port below. WSJTX and Serial use separate threads.
#       The serial thread is stopped and started with the GUI ON/OFF button.  It will turn off on detection of serial port issues.
#       Press the button to restore coms once fixed.  If UDP is chosen at statup instead of a COM port, the serial thread is disabled from startup. 
#       At startup "UDP" will be at the start of the USB comm ports list, choose this to use UDP for meter and decoder control.  

#       This program also supports the K7MDL remote rotator controller over UDP in its own thread.  
#       Use ROTATOR_ENABLE=1 flag defined below to enable this feature to display in the UI and allow the rotor control UDP thread to start.
#       There is a rotator configuration window to set up rotor start point, offset, manual limits (CW and CCW) and up to 10 presets.  
#       The rotator part is very new and still under construction on the Python side.
#
#   KitProg usage (in place of the main board):
#       This program controls an embedded KitProg programmer board version (PSoC5 with fewer IO pins) same as the full size PSoC5LP board. 
#       The programming board may be snapped off the Main CY8CKIT-059 dev module and used 
#       standalone. It has a special bootloader installed that can load a user app. A Bootloader component
#       included in the TopDesign drawing must be enabled and a new target CPU platform selected
#       (-039 variant from the list, the -097 is the main device variant) 
#       The Tools->Bootloader Host utility is used to upload the app program to the bootloader on the 
#       KitProg board. To see the board in the Bootloader Host, unplug the KitProg, hoid the reset button
#       down, plug the KitProg back into the USB cable then let go of the switch.  You can now download.
#       At completion of download, power cycle the Kitprog and your app will run normally thereafter.
#
#   All capabilities are controlled by serial port or UDP commands (an API of sorts) which this App leverages.  Not all commands are used anymore as better
#       commands such as in the calibraton area are preferred. Some commands are yet to be implemented in the GUI.
#    
#   This program reuses a version of the Nextion Arduino library on GitHub partially ported to C by another Github user then further modified.
#       https://github.com/itead/ITEADLIB_Arduino_Nextion
#       
#       Some modifications were needed in the UART area and some likely compiler bugs were found and worked
#       around.  Not all commands are supported by library calls so sprintf + sendcommand() functions are used
#       to send any command.  Sometimes a result is expected and the library functions will collect those.  Not
#       doing so results in some delay or confusion if you are looking for a specific return message (like a get
#       value command stacked behind a status message). 
#      
#   Uses the awesome WSJT-X python decoding package py-WSJTX 
#       https://github.com/bmo/py-wsjtx
#
#   The files are included in this release package. For original py-WSJTX download the files and extract into
#        the same folder where you locate this script.
#           for example this script uses the path to import the module from   
#                   pywsjtx.extra.simple_server.SimpleServer     
#           which is the same as ".\pywsjtx\extra\" on Windows OS so keep these pathname structures in sync

#   Requires the pySerial package to be installed in your Python environment.  
#   If you use pip try the following to install them if needed.
#       pip install pySerial

#  *********************************************************************************************************
#   Usage:  pyRFPowerMeter 
#       prompts you for a COM port name such as "COM1" or "UDP" where your K7MDL Arduino RF power meter is attached
#   Usage:  pyRFPowerMeter COM6
#       Specify the port name on the command line and it will start up without user interaction
#   Usage:  pyRFPowerMeter COM6 HIDE
#       Specify the port name on the command line and hide the frame's title bar to save desktop space
#  *********************************************************************************************************

# This app is the companion application to the PSOC5LP and Arduino based RF power meter poject by K7MDL
#   It has no usage without one or more of the Arduino/PSoC5 meters.  This app listens to a serial port and 
#   displays the results in a small fixed size GUI window.  
#   It also sends commands to the meter such as to change calibration sets when you change frequency
#   You could emulate the same simple data format of 8 string fields and use this for your own device
#   The deafult serial rate (found at bottom of code below) is 115200 to match the default in my PSoC5/Arduino meter code

# This app accepts 2 command line arguments --  The serial port to use and the meter ID (100-119).
#   It will prompt for a USB Serial Port if one is not supplied on teh command line
#   In normal usage you would specify the com port to be used on the command line in a desktop shortcut or a batch file.  
#   You could also specify the "port_name" in the code at the bottom of this script

# Change these 2 lines to suit your station
myTitle = ("K7MDL Remote Power Meter " + PowerMeterVersionNum)      # Windows Title Bar Text

# edit these to match your meter ID and Rig/Location text for this meter instance
myRig = "K3-HF"       # Rig name and location - about 10 characters max
myRig_meter_ID = "101"                 #  Change to set your default meter ID.  Overridden on cmd line or config file
                           # --> Always 3 digits, 100 to 119 only allowed.  
#myWSJTX_ID = "WSJT-X-None"     # "WSJT-X" default as of WSJT-X version V2.1.   Change this to match your WSJT-X instance name. See below.
#myWSJTX_ID = "WSJT-X - K3-VHF"      #  Personalized example - Change this to match your WSJT-X instance name. 
myWSJTX_ID = "NONE"  # Ignore WSJTX comms
# Can name your WSJT-X instance on startup with command line -r <rigname> in a desktop shortcut

# examples to inspire ....
#myRig = "K3 WA"           # My home in WA state
#myRig_meter_ID = "102"    # Change to match your power meter ID.

#myRig = "HF"              # the HF rig
#myRig_meter_ID = "103"    # Change to match your power meter ID.

#myRig = "MicroWave"       # a microwave transverter maybe
#myRig_meter_ID = "104"    # Change to match your power meter ID.

#myRig = "Field"           # sample name suggesting meter is a standalone used for testing, not assigned to a antenna or radio 
#myRig_meter_ID = "105"    # Change to match your power meter ID.

# addressing information of target
HIDE_POWER_INFO = 1   # set to 0 to show (normal) or 1 to hide Ref and SWR info only, 2 to hide all (Fwd, Ref and SWR)
ROTOR_ENABLE = 1  # 1 is ENABLED, any other value or commented out is DISABLED
myRotator_meter_ID = "100"        #  Change to match the meterIS in your rotator.
IPADDR_OF_ROTOR = '192.168.2.189'  # for rotator controller
PORTNUM_OF_ROTOR_SENDTO = 7946     # rotator's UDP port
IPADDR_OF_METER = '192.168.2.190'   # for RF Wattmeter/Band Decoder
PORTNUM_OF_METER_SENDTO = 7941      # wattmeter's UDP port
LEGACY_METER_LISTEN_PORT = 7940     # pre-3.0 meter's fixed reply port
#MY_UDP_IP = '224.255.0.1'       # multicast address and port alternative
MY_UDP_IP = "127.0.0.1"        # default local machine address
WSJTX_UDP_PORT = 2239  #2238  #2237 normal            # change to match your WSJTX source of data port number. 2237 is a common WSJTX default port.  See below for more info...
# I am using 2334 with JTAlert re-broadcasting

#  This program can optionally use WSJT-X UDP reporting broadcasts to automatically track your radio's frequency and send a command
#       to the Arduino RF Power meter to load the approriate calibration set.  11 bands are provided today.  
#       The remaining bands are all the VHF+ bands up to 10GHz by default  
#       You can change the labels in the code for the button band names to be anything.  Can also change them in the Arduino side.
#       The name is just a label, in the Arduino side is it used as a more friendly way to say BandX and represent a correspnding set of 
#           coupling factor + any attenuators + any cal correction factor for the detectors at a given frequency for 
#           the forward and reflected ports of a particular dual direction coupler.  
#       If you change couplers be sure to set new calibratiuon factors in the Arduino side as they are frequency sensitive as well as
#           could have different coupling factors such as 20dB or 30dB on each port.  
#       Single port couplers can be used as the dBm fields will be zero when the Forward port Watts is reported as 0W.  
#           The values will drift around on the unused port at other time and the SWR value may fluctuate.  Can edit these fields to blank if desired
#       In a pinch you could adjsut the incoming data values here.
#  WSJT uses 2237 to talk to JTAlert.  JTAlert can rebroadcast and uses 2334 by default.  
#  These ports can be changed in each program
#  Cannot open both this app and JTAlert on 2237 - bind conflict so set this app's port to 2334 to match the JTAlert
#  ==> If not using JTAlert make sure this port number is the same as configured in WSJT-X "UDP Port Number" field in Setting->Reporting tab
#  WSJT uses 2333 default for logged contact broadcast  
#  Can also use multicast address with WSJT but not sure how other programs like JTAlert work with it

#  If running multiple instances of WSJT-X (including on the same address for multicast usage)
#      you neeed to use the WSJTX ID to map the instance messages to the correct power meter app ID field.
#      Change the ID in the Arduino side code and set myRig__meter_ID above to match.  Must use a unique com port for each meter
#  By default the code here has wsjtx_id set to None and will read any and all WSJT-X instance status messages received.  
#      This will have the effect of constantly switching bands if the instances are reporting different frequency bands
#      You can asign a bogus UDP port nnumber to shut off WSJT-X message reception or tailor the WSJT-ID value described next.
#  
#  Each instance of WSJT-X has an instance name set with -rigname.  This name wil be used as the WSJTX_ID in all network messages
#  By default the this program is not filtering on this ID so wil lread any instance, including multiple instances which can get confusing
#  Change the WSJT-X ID in this code from None to teh name that matches your rigname.  
#  You can see the actual WSJTX ID received as it is dislayed in the terminal window each time a heartbeat is received
#      This is a section of the relevent code used in this script
#           if wsjtx_id is None and (type(the_packet) == pywsjtx.HeartBeatPacket):
#               # We have an instance of WSJTX
#               print("WSJT-X is detected, id is {}".format(the_packet.wsjtx_id))
#               print("--> HeartBeatPacket Received")
#               wsjtx_id = the_packet.wsjtx_id

# Global Vars
global s            # used to get network packet data
own_call = ""       # used for meter ID in Radio field of GUI when only network is on.
last_freq = ""      # used for detecting band changes from network
# This boolean variable will save the communications (comms) status
comms  = None   #  False is off.  App.comm wil then toggle to on state.
ser = None
port_name = None
restart_serial = 0
meter_protocol_monitor = meter_protocol.MeterProtocol()
heartbeat_timer = 0
send_meter_cmd_flag = False   # Boolean to gate Serial thread to send cmd byte to meter.  Cmd comes from USB thread
meter_command_lock = threading.Lock()
meter_command_owner = None
meter_command_inflight = False
meter_reset_owner = None
meter_reset_claim_sequence = None
out = ""
s_data = ""
cmd = ""
cmd_data = ""
meter_data = ["","","","","","","","","",""]
meter_data_fl  = [0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0] # stores the same info in same psotion when possible as a float
meter_data2 = ["","","","","","","","","",""]
meter_data_fl2  = [0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0] # stores the same info in same psotion when possible as a float
cal_flag = 0
cal_response: Tuple[int, str, str, str, Tuple[str, ...]] = (0, "", "", "", ())
cmd_flag = 0
cmd_progress_response: Tuple[int, str] = (0, "")
FwdVal_Hi = ""
FwdVal_Lo = ""
RefVal_Hi = ""
RefVal_Lo = ""
hide_titlebar = FALSE
Dis_OTRPS_Ch_flag = 0
Inp_Val = 0
PortA_Val = 0
PortB_Val = 0
PortC_Val = 0
InputPort_pattern = 0
PortA_pattern = 0
PortB_pattern = 0
PortC_pattern = 0
PTT_IN_POLARITY_Val = 0
PTT_OUT_POLARITY_Val = 0
CW_KEY_OUT_POLARITY_val = 0
PORTA_IS_PTT_Val = 0
PORTB_IS_PTT_Val = 0
PORTC_IS_PTT_Val = 0
my_git_site = "https://github.com/K7MDL2/RF-Power-Meter-V1"
pywsjtx_git_site = "https://github.com/bmo/py-wsjtx"
nextion_git_site = "https://github.com/itead/ITEADLIB_Arduino_Nextion"
update_cfg_win_callback = None
rotor_action = ["",""]
rotor_busy = False
rotor_data = ["","","","","","","","","","",""]
send_rotor_cmd_flag = False
rotor_cmd = ""
rotor_cmd_data = ""
TX_Status = "0"  # 0 is RX, 1 is TX state, updated by message 173 from meer for realtime state

# ---------- Startup selections config file handling ----------
# The startup dialog saves its selections (port, meter ID, optional meter IP address)
# to a JSON config file. A state file remembers the last config file used so it is
# reloaded on the next start. Browse in the dialog opens a different config file.
APP_DIR = os.path.dirname(os.path.abspath(sys.executable if getattr(sys, "frozen", False) else __file__))
STATE_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_state.json")
DEFAULT_CONFIG_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_config.json")
STARTUP_WINDOW_POSITION_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_startup_window.json")
METER_CONFIG_POSITION_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_meter_config_window.json")
CAL_PREFS_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_cal_prefs.json")
DEFAULT_CAL_PREFS = {"units": "Watts", "pwr_hi": "100", "pwr_lo": "10"}


def load_cal_power_prefs(path=None):
    prefs = dict(DEFAULT_CAL_PREFS)
    target = path or CAL_PREFS_FILE
    try:
        with open(target, "r", encoding="utf-8") as stream:
            data = json.load(stream)
    except (OSError, ValueError):
        return prefs
    if not isinstance(data, dict):
        return prefs
    units = data.get("units")
    if units in ("Watts", "dBm"):
        prefs["units"] = units
    for key in ("pwr_hi", "pwr_lo"):
        value = data.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            value = str(value)
        if isinstance(value, str) and value.strip():
            prefs[key] = value.strip()
    return prefs


def save_cal_power_prefs(units, pwr_hi, pwr_lo, path=None):
    target = path or CAL_PREFS_FILE
    payload = {
        "units": units if units in ("Watts", "dBm") else DEFAULT_CAL_PREFS["units"],
        "pwr_hi": str(pwr_hi).strip() or DEFAULT_CAL_PREFS["pwr_hi"],
        "pwr_lo": str(pwr_lo).strip() or DEFAULT_CAL_PREFS["pwr_lo"],
    }
    try:
        with open(target, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2)
    except OSError as error:
        print("Could not save calibration power preferences {}: {}".format(target, error))
METER_TABLE_POSITION_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_meter_table_window.json")
ROTATOR_CONFIG_POSITION_FILE = os.path.join(APP_DIR, "pyRFPowerMeter_rotator_config_window.json")
ACTIVE_PROFILE_PATH = None


def current_station_profile():
    return {
        "profile_name": myRig,
        "port": port_name or ("UDP" if comms is None else ""),
        "meter_id": str(myRig_meter_ID),
        "meter_ip": IPADDR_OF_METER,
        "meter_port": PORTNUM_OF_METER_SENDTO,
        "hide_power_info": HIDE_POWER_INFO,
        "hide_titlebar": bool(hide_titlebar),
        "wsjtx_port": WSJTX_UDP_PORT,
        "rotor_enable": bool(ROTOR_ENABLE == 1),
        "rotor_ip": IPADDR_OF_ROTOR,
        "rotor_port": PORTNUM_OF_ROTOR_SENDTO,
        "rotor_id": str(myRotator_meter_ID),
    }


def apply_station_profile(profile, profile_path=None):
    global myRig, myTitle, myRig_meter_ID, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO
    global HIDE_POWER_INFO, hide_titlebar, WSJTX_UDP_PORT, ROTOR_ENABLE
    global IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO, myRotator_meter_ID
    global ACTIVE_PROFILE_PATH, WINDOW_POSITION_FILE
    prof = station_profiles.normalize_profile(profile)
    myRig = prof["profile_name"]
    myTitle = "RF Power Meter & Band Decoder - " + myRig
    myRig_meter_ID = prof["meter_id"]
    IPADDR_OF_METER = prof["meter_ip"]
    PORTNUM_OF_METER_SENDTO = prof["meter_port"]
    HIDE_POWER_INFO = prof["hide_power_info"]
    hide_titlebar = bool(prof["hide_titlebar"])
    WSJTX_UDP_PORT = prof["wsjtx_port"]
    ROTOR_ENABLE = 1 if prof["rotor_enable"] else 0
    IPADDR_OF_ROTOR = prof["rotor_ip"]
    PORTNUM_OF_ROTOR_SENDTO = prof["rotor_port"]
    myRotator_meter_ID = prof["rotor_id"]
    ACTIVE_PROFILE_PATH = profile_path
    WINDOW_POSITION_FILE = station_profiles.profile_window_position_path(APP_DIR, profile_path)
    return prof

def read_last_config_path():
    try:
        with open(STATE_FILE, "r", encoding="utf-8") as f:
            path = json.load(f).get("config_file", "")
        if path and os.path.isfile(path):
            return path
    except (OSError, ValueError):
        pass
    return DEFAULT_CONFIG_FILE

def write_last_config_path(path):
    try:
        with open(STATE_FILE, "w", encoding="utf-8") as f:
            json.dump({"config_file": path}, f, indent=2)
    except OSError as e:
        print("Could not write state file {}: {}".format(STATE_FILE, e))

def read_startup_config(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            cfg = json.load(f)
        if not isinstance(cfg, dict):
            raise ValueError("config must be a JSON object")
        return cfg
    except (OSError, ValueError) as e:
        print("No startup config loaded from {}: {}".format(path, e))
        return {}

def write_startup_config(path, port, meter_id, meter_ip):
    try:
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            if not isinstance(cfg, dict):
                raise ValueError("config must be a JSON object")
        else:
            cfg = {}
        cfg.update(port=port, meter_id=meter_id, meter_ip=meter_ip)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
        return True
    except (OSError, ValueError) as e:
        print("Could not write config file {}: {}".format(path, e))
        return False

def valid_ip_address(text):
    parts = text.split(".")
    if len(parts) != 4:
        return False
    try:
        return all(part.isdigit() and 0 <= int(part) <= 255 for part in parts)
    except ValueError:
        return False

def cancel_subwindow_afters(window):
    after_ids = getattr(window, "_after_ids", None)
    if not after_ids:
        return
    for after_id in list(after_ids):
        try:
            window.after_cancel(after_id)
        except tk.TclError:
            pass
    after_ids.clear()


def schedule_subwindow_after(window, delay_ms, callback):
    if window is None or getattr(window, "_closing", False):
        return None
    try:
        if not window.winfo_exists():
            return None
    except tk.TclError:
        return None
    if not hasattr(window, "_after_ids"):
        window._after_ids = set()
    holder = [None]

    def runner():
        if holder[0] is not None:
            window._after_ids.discard(holder[0])
        if getattr(window, "_closing", False):
            return
        try:
            if not window.winfo_exists():
                return
        except tk.TclError:
            return
        callback()

    try:
        after_id = window.after(delay_ms, runner)
    except tk.TclError:
        return None
    holder[0] = after_id
    window._after_ids.add(after_id)
    return after_id


def configure_editor_position(window, path, width, height, x, y, on_close=None):
    position = read_window_position(window, path)
    if position is not None:
        x, y = position
    window.geometry('%dx%d+%d+%d' % (width, height, x, y))
    window.update_idletasks()
    last_position = [window.winfo_x(), window.winfo_y()]
    window.bind("<Configure>", lambda event: remember_window_position(
        window, event, last_position), add="+")

    def cancel_afters():
        after_ids = getattr(window, "_after_ids", None)
        if not after_ids:
            return
        for after_id in list(after_ids):
            try:
                window.after_cancel(after_id)
            except tk.TclError:
                pass
        after_ids.clear()

    def close():
        if getattr(window, "_closing", False):
            return
        window._closing = True
        cancel_afters()
        if callable(on_close):
            try:
                on_close()
            except Exception as error:
                print("Error in subwindow close handler: {}".format(error))
        save_window_position(window, last_position, path)
        try:
            if window.winfo_exists():
                window.destroy()
        except tk.TclError:
            pass

    window.protocol("WM_DELETE_WINDOW", close)
    window.bind("<Destroy>", lambda event: cancel_afters() if event.widget is window else None, add="+")
    return close


def create_subwindow(parent, title, position_file=None, width=None, height=None, x=None, y=None, on_close=None):
    window = tk.Toplevel(parent) if parent is not None else tk.Toplevel()
    window._after_ids = set()
    window._closing = False
    window.title(title)
    if position_file and width is not None and height is not None:
        if x is None:
            x = int(window.winfo_screenwidth() / 3)
        if y is None:
            y = int(window.winfo_screenheight() / 30)
        configure_editor_position(window, position_file, width, height, x, y, on_close=on_close)
    else:
        if width is not None and height is not None:
            if x is None:
                x = int(window.winfo_screenwidth() / 3)
            if y is None:
                y = int(window.winfo_screenheight() / 30)
            window.geometry('%dx%d+%d+%d' % (width, height, x, y))

        def close():
            if getattr(window, "_closing", False):
                return
            window._closing = True
            cancel_subwindow_afters(window)
            if callable(on_close):
                try:
                    on_close()
                except Exception as error:
                    print("Error in subwindow close handler: {}".format(error))
            try:
                if window.winfo_exists():
                    window.destroy()
            except tk.TclError:
                pass

        window.protocol("WM_DELETE_WINDOW", close)
        window.bind("<Destroy>", lambda event: cancel_subwindow_afters(window) if event.widget is window else None, add="+")
    return window

def enable_window_drag(root, handle, set_cursor=True):
    drag_offset = [0, 0]

    def start_drag(event):
        drag_offset[:] = [event.x_root - root.winfo_x(), event.y_root - root.winfo_y()]

    def drag(event):
        x = event.x_root - drag_offset[0]
        y = event.y_root - drag_offset[1]
        root.geometry("+{}+{}".format(x, y))

    if set_cursor:
        handle.configure(cursor="fleur")
    handle.bind("<ButtonPress-1>", start_drag, add="+")
    handle.bind("<B1-Motion>", drag, add="+")
# ---------- end startup config handling ----------


def isfloat(x):
    # Check if the received 4 characters can be converted to a float
    try:
        float(x)
        return True
    except ValueError:
        return False
#
#__________  UDP Rotator Network handler in its own thread.  ________________________________________________________________
#               Monitors and Commands Rotator controller
#
def open_udp_socket(port=0):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if port:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if os.name != "nt" and hasattr(socket, "SO_REUSEPORT"):
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
        sock.bind(("", port))
        sock.settimeout(0.2)
    except OSError:
        sock.close()
        raise
    return sock


def is_usb_serial_port(port_info):
    """Cross-platform filter for USB serial ports on Windows, Linux, Raspberry Pi OS, and macOS.

    Accepts pyserial ListPortInfo objects (which have __getitem__ but no __len__)
    or (device, desc, hwid) tuples.
    Excludes non-USB Linux platform UARTs such as /dev/ttyS* and /dev/ttyAMA*.
    """
    device = str(getattr(port_info, "device", port_info[0]))
    desc_val = getattr(port_info, "description", None)
    if desc_val is None:
        try:
            desc_val = port_info[1]
        except IndexError:
            desc_val = ""
    hwid_val = getattr(port_info, "hwid", None)
    if hwid_val is None:
        try:
            hwid_val = port_info[2]
        except IndexError:
            hwid_val = ""
    desc = str(desc_val) if desc_val is not None else ""
    hwid = str(hwid_val) if hwid_val is not None else ""
    if device.startswith(("/dev/ttyACM", "/dev/ttyUSB", "/dev/cu.usb", "/dev/tty.usb", "/dev/serial/by-id/")):
        return True
    if device.startswith("/dev/"):
        hwid_upper = hwid.upper()
        return "USB" in hwid_upper or "VID:PID" in hwid_upper
    return "USB" in desc.upper() or "USB" in hwid.upper()


class UDP_Rotor(Thread):
    def __init__(self):
        #self.setDaemon(True)
        # Call Thread constructor
        super().__init__()
        if ROTOR_ENABLE == 0:
            raise RuntimeError("Rotator feature is not enabled")
        self.sock = open_udp_socket()
        self.keep_running_UDP_Rotor = True
        print(" UDP Rotor Network Thread Startup ^^^^^^^^^^")

    def stop(self):
        # Call this from another thread to stop the serial handling process
        self.keep_running_UDP_Rotor = False
        print(" UDP Rotor Control Network Thread Stopping ^^^^^^^^^^")

    def run(self):
        next_keepalive = 0
        try:
            while self.keep_running_UDP_Rotor:
                if time.monotonic() >= next_keepalive:
                    try:
                        self.sock.sendto(b"RFPM_KEEPALIVE", (IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
                    except OSError as e:
                        print("Rotator keepalive failed: {}".format(e))
                    next_keepalive = time.monotonic() + 2
                self.UDP_Rotor_Rx()
                self.UDP_Rotor_Tx()
                time.sleep(0.05)
        finally:
            try:
                self.sock.sendto(b"RFPM_RELEASE", (IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
            except OSError as e:
                print("Rotator release failed: {}".format(e))
            self.sock.close()

    def UDP_Rotor_Tx(self):
        global rotor_cmd
        global rotor_cmd_data   # UI buttons for rotator commands will set flag true and populate rotor_cmd and rotor_cmd_data
        global send_rotor_cmd_flag
        global myRotator_meter_ID
       
        if (send_rotor_cmd_flag == True and ROTOR_ENABLE == 1):  
            print("Send UDP Rotor Commands")
            send_rotor_cmd_flag = False  
            try:
                # send the command
                m = "{},120,{},{},{}" .format(myRotator_meter_ID,rotor_cmd,rotor_cmd_data,'\n').encode()
                self.sock.sendto(m, (IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
                print("TX to Rotator Controller Msg = {}" .format(m)) 
            except OSError as e:
                print("TX to Rotator Controller FAILED Error = {}" .format(e)) 
        #time.sleep(0.1) 
           
    def UDP_Rotor_Rx(self):
        global rotor_data
        global rotor_action
        global rotor_busy
        buf = {}
        r_data = None
        
        if (ROTOR_ENABLE == 1):          
            #print(" Listening for UDP Rotator Controller messages")        
            try:                
                buf, sender = self.sock.recvfrom(1024)
                #if sender > 1000: print(sender)    # just gets rid of unused var error, does nothing for us here.
                #print("Received message before decode: {}" .format(buf))
                r_data = buf.decode()
                if r_data == "RTR1-BUSY":
                    if not rotor_busy:
                        print("Rotator busy: another desktop has control")
                    rotor_busy = True
                    return
                if r_data.startswith("RTR1"):
                    rotor_busy = False
                
                #try:
                #    r_data = buf.decode("utf-8")  #encoding='ascii', errors='ignore')
                #except:
                #    r_data = buf.decode("ascii", errors='ignore')
                #if s_data[0][0] == "R":
                #    print("ROTOR CMD received message echo: {}" .format(r_data))
                #else:
                #print("received message: {}" .format(r_data))
                #pd.get_power_data(pd, str(r_data))   # usew this for now, latewr separate out.
                if r_data != '':
                    tempstr =  str(r_data).split('\r')
                    #print("ROTOR DATA = {}" .format(tempstr))
                    # break out rotator controller messages
                    if tempstr[0][0] == 'R' and tempstr[0][1] == 'T' and tempstr[0][2] == 'R' and tempstr[0][3] == '1':                                                            
                        if (tempstr[0][4] != ':'):                        
                            rotor_action[0] = str(tempstr[0])    # store this to append to next AZ print for compactness                                            
                            return
                        else:
                            if rotor_action == {}:
                                rotor_action[0] = ""  # initialize var first time used or it wont print below until a command is given.
                        #print("Rotor Status {}" .format(tempstr[0]))
                        rotor_data = str(tempstr[0]).split(" ")
                        #print("{} {}" .format(rotor_data[10], rotor_action[0]))   # print out Az and last action, if any.  These messages will alternate so combine them here.
                        rotor_action[0] = ""
                        return
            except UnicodeDecodeError: # catch error and ignore it
                print("Unicode decode error caught")  # will get this on CPU resets
            except socket.timeout:
                pass
                #print("Timeout on data received from UDP")
            except socket.error:
                #print("No data received from UDP")    
                pass
        #time.sleep(0.1)
# 
#_________  UDP Message Handler in its own thread______________________________________________________________________________
#   Separate threads for WSJTX and UDP comms to the meter and the serial comms.  
#  
class UDP_Meter(Thread):
    def __init__(self):
        #self.setDaemon(True)
        # Call Thread constructor
        super().__init__()
        self.keep_running_UDP = True
        print(" UDP Network Thread Startup ^^^^^^^^^^")
        if comms != None:
            raise RuntimeError("Cannot start meter UDP while serial communication is selected")
        self.sock = open_udp_socket()
        self.maintenance_commands = queue.Queue()
        self.legacy_sock = None
        self.legacy_socket_error = None
        try:
            self.legacy_sock = open_udp_socket(LEGACY_METER_LISTEN_PORT)
            self.legacy_sock.setblocking(False)
            meter_session.set_external_legacy_receiver(True)
        except OSError as error:
            if self.legacy_sock is not None:
                self.legacy_sock.close()
                self.legacy_sock = None
            meter_session.set_external_legacy_receiver(False)
            self.legacy_socket_error = str(error)
            print(f"Legacy meter UDP port {LEGACY_METER_LISTEN_PORT} unavailable: {error}")

    def request_legacy_capture(self, token):
        self.maintenance_commands.put((token, "252"))
        self.maintenance_commands.put((token, "60"))

    def stop(self):
        # Call this from another thread to stop the serial handling process
        self.keep_running_UDP = False
        print(" UDP Network Thread Stopping ^^^^^^^^^^")

    def run(self):
        next_keepalive = 0
        subscribed = False
        try:
            while self.keep_running_UDP:
                if time.monotonic() >= next_keepalive:
                    try:
                        message = b"RFPM_KEEPALIVE" if subscribed else b"RFPM_SUBSCRIBE"
                        self.sock.sendto(message, (IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
                        if not subscribed:
                            request = f"{myRig_meter_ID},120,{meter_protocol.VERSION_COMMAND},,\n"
                            self.sock.sendto(request.encode("ascii"), (IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
                        subscribed = True
                    except OSError as e:
                        print("Meter subscription/keepalive failed: {}".format(e))
                    next_keepalive = time.monotonic() + 2
                self.UDP_Rx()
                self.UDP_Rx_legacy()
                self.UDP_Tx()
                time.sleep(0.01)
        finally:
            meter_protocol_monitor.fail_capture("Meter UDP connection stopped during legacy capture")
            self.sock.close()
            if self.legacy_sock is not None:
                self.legacy_sock.close()
            meter_session.set_external_legacy_receiver(False)
    
    def UDP_Tx(self):
        global comms
        global myRig_meter_ID
       
        if comms is None:
            try:
                token, maintenance_command = self.maintenance_commands.get_nowait()
            except queue.Empty:
                pass
            else:
                if not meter_protocol_monitor.capture_is_active(token):
                    return
                if discard_meter_command():
                    meter_protocol_monitor.fail_capture("A meter command was requested during legacy capture")
                    return
                try:
                    request = f"{myRig_meter_ID},120,{maintenance_command},,\n".encode("ascii")
                    if self.sock.sendto(request, (IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO)) != len(request):
                        meter_protocol_monitor.fail_capture("Legacy capture command had a short UDP write")
                except OSError as error:
                    meter_protocol_monitor.fail_capture(f"Legacy capture UDP command failed: {error}")
                return
            if meter_protocol_monitor.is_capturing():
                if discard_meter_command():
                    meter_protocol_monitor.fail_capture("A meter command was requested during legacy capture")
                return
            command = claim_meter_command()
            if command is None:
                return
            command_name, command_data, _owner = command
            print("send commands")
            try:
                # send the command
                m = "{},120,{},{},{}" .format(myRig_meter_ID,command_name,command_data,'\n').encode()
                self.sock.sendto(m, (IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
                print("TX to CPU Msg = {}" .format(m)) 
            except OSError as e:
                print("TX to CPU FAILED Error = {}" .format(e)) 
            finally:
                finish_meter_command(command)
        #time.sleep(0.1) 

    def UDP_Rx_legacy(self):
        if self.legacy_sock is None or comms is not None:
            return
        for _ in range(64):
            try:
                data, sender = self.legacy_sock.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError as error:
                meter_protocol_monitor.fail_capture(f"Legacy meter UDP receive failed: {error}")
                print(f"Legacy meter UDP receive failed: {error}")
                self.legacy_sock.close()
                self.legacy_sock = None
                self.legacy_socket_error = str(error)
                return
            text = data.decode("utf-8", errors="ignore")
            if text:
                meter_session.dispatch_legacy_packet(sender[0], text)
            if sender[0] != IPADDR_OF_METER:
                continue
            if text:
                meter_protocol_monitor.feed(text)
                Power_Data().get_power_data(text)
           
    def UDP_Rx(self):
        global s_data
        global comms
        pd = Power_Data()
        if (comms == None):
            try:
                buf, sender = self.sock.recvfrom(4096)
                s_data = buf.decode(encoding="utf-8", errors='ignore')
                if not s_data:
                    return
                meter_protocol_monitor.feed(s_data)
                if s_data[0] == ">":
                    print("CMD received message echo: {}" .format(s_data))
                pd.get_power_data(str(s_data))
            except UnicodeDecodeError:
                print("Unicode decode error caught")
            except (BlockingIOError, socket.timeout):
                pass
            except socket.error:
                pass
#
#__________  Network handler in its own thread.  ________________________________________________________________
#               Monitors WSJT-X broadcast packets to extract frequency for band changing
#   
class WSJTX_Decode(Thread):   # WSJTX and UDP rx thread
    def __init__(self):
        # Call Thread constructor
        super().__init__()
        #self.setDaemon(True)
        self.daemon = True
        self.keep_running_WSJTX = True
        #print("WSJTX Start")
        global s
        s = simple_server.SimpleServer(MY_UDP_IP, WSJTX_UDP_PORT, timeout=2.0)
        #s = pywsjtx.extra.simple_server.SimpleServer(UDP_IP, UDP_PORT, timeout=2.0)
        print(" Starting WSJT-X Network Thread")

    def stop(self):
        # Call this from another thread to stop the WSJTX_Decode
        self.keep_running_WSJTX = False
        print(" Stopping WSJTX network thread^^^^^^^^^^")
        #print(thread_names)

    #def run(self):
        # This will run when you call .start method
        while self.keep_running_WSJTX:          
            self.wsjt_reader()   # Check for WSJT-X packets

    def wsjt_reader(self):
        # We use select here so that we are not *hung* forever in recvfrom.
        # We'll wake up every .5 seconds to check whether we should keep running
        #rfds, _wfds, _xfds = select.select([self.sock], [], [], 0.5)
        #if self.sock in rfds:    
        wsjtx_id = None    
        global last_freq
        global meter_data
        global own_call
        global heartbeat_timer
        global band
        
        #print("Listening for WSJTX messages")
        #time.sleep(0.5)
        (pkt, addr_port) = s.rx_packet()
        if (pkt != None):
            the_packet = pywsjtx.WSJTXPacketClassFactory.from_udp_packet(addr_port, pkt)
            print("Looking only for WSJT-X ID of : {}" .format(myWSJTX_ID))
            if wsjtx_id is None and (type(the_packet) == pywsjtx.HeartBeatPacket):                
                # we have an instance of WSJTX
                print("WSJT-X is detected, id is {}".format(the_packet.wsjtx_id))
                print("--> HeartBeatPacket Received")
                wsjtx_id = the_packet.wsjtx_id
                heartbeat_timer = 0  # reset upcounter
            if type(the_packet) == pywsjtx.StatusPacket:
                wsjtx_id = the_packet.wsjtx_id
                own_call = the_packet.de_call
                if wsjtx_id == myWSJTX_ID:   # match on a selected instance of WSJT-X only
                    print("Status message received from WSJT-X ID {} for call {}: " .format(wsjtx_id, own_call))
                    freq = str(the_packet.dial_frequency)
                    freq = str(freq[:-6])                    
                    if  freq != "":                     
                            band = meter_data[2]
                            band = str(band[:-3])
                            if band != freq or freq != last_freq:
                                #print(" Meter band not matched to radio: Meter: {}  Radio: {}" .format(band, freq))                    
                                Send_Mtr_Cmds().send_meter_cmd(int(freq), "", False)
                                print('{} {} {} {} {} {}' .format("Dial Frequency is : ", freq, "    Was : ", last_freq, "   Meter Band : ", band))                            
                                last_freq = freq                                
                            else:
                                print("Frequency Now " + freq)       
        #time.sleep(0.1)
#
#_________  Serial Port Handler in its own thread______________________________________________________________________________
#  Handles the Serial Port Rx and TX duties
#
class Serial_RxTx(Thread):
    def __init__(self, port: serial.Serial):
        # Call Thread constructor
        super().__init__()
        self.port = port
        self.maintenance_commands = queue.Queue()
        self._rx_buffer = ""
        self.open_serial_port()        
        self.keep_running = True
        print(" ^^^^^^^^^^^^^serial thread startup ^^^^^^^^^^")

    def stop(self):
        # Call this from another thread to stop the serial handling process
        self.keep_running = False
        self.close_serial_port()

    def run(self):
        # This will run when you call .start method
        if self.port.is_open:
            try:
                request = f"{myRig_meter_ID},120,{meter_protocol.VERSION_COMMAND},,\n".encode("ascii")
                if self.port.write(request) != len(request):
                    print("Meter protocol query failed: short serial write")
                enable_ser = f"{myRig_meter_ID},120,209,1,\n".encode("ascii")
                self.port.write(enable_ser)
            except serial.SerialException as error:
                print("Meter protocol query failed: {}".format(error))
        while self.keep_running:
            self.meter_reader()
            self.ser_meter_cmd()

    def open_serial_port(self):
        print(" Attempting to open Serial port in Thread^^^^^^^^^^")
        if not self.port.is_open:
            try:
                self.port.open()
                self.port.reset_input_buffer()
            except serial.SerialException:
                print ("error communicating...: " + str(port_name))
        else:
            print("Cannot open serial port "  + str(port_name))

    def close_serial_port(self):
        if self.port.is_open:
            try:
                self.port.close()
            except serial.SerialException:
                print ("error communicating while closing serial port: " + str(port_name))
        else:
            print("Serial port already closed:  "  + str(port_name))

    def request_legacy_capture(self, token):
        self.maintenance_commands.put((token, "252"))
        self.maintenance_commands.put((token, "60"))

    def ser_meter_cmd(self):
        global send_meter_cmd_flag
        try:
            maintenance = self.maintenance_commands.get_nowait()
        except queue.Empty:
            maintenance = None
        if maintenance is not None:
            token, maintenance_command = maintenance
            if not meter_protocol_monitor.capture_is_active(token):
                return
            if discard_meter_command():
                meter_protocol_monitor.fail_capture("A meter command was requested during legacy capture")
                print("Meter command rejected during legacy capture")
                return
            if not self.port.is_open:
                meter_protocol_monitor.fail_capture("Serial port closed during legacy capture")
                return
            try:
                request = f"{myRig_meter_ID},120,{maintenance_command},,\n".encode("ascii")
                if self.port.write(request) != len(request):
                    meter_protocol_monitor.fail_capture("Legacy capture command had a short serial write")
            except serial.SerialException as error:
                meter_protocol_monitor.fail_capture(f"Legacy capture command failed: {error}")
            return
        if meter_protocol_monitor.is_capturing():
            if discard_meter_command():
                meter_protocol_monitor.fail_capture("A meter command was requested during legacy capture")
                print("Meter command rejected during legacy capture")
            return
        if comms != None:
            if self.port.is_open:
                command = claim_meter_command()
                if command is None:
                    return
                command_name, command_data, owner = command
                retry = False
                try:
                    print("---> Write Cmd:{}  Cmd2:{}" .format(str(command_name), str(command_data)))
                    request = "{},120,{},{},{}" .format(myRig_meter_ID,command_name,command_data,'\n').encode()
                    written = self.port.write(request)
                    if written != len(request):
                        print("Meter command had a short serial write; outcome is unknown")
                        return
                    print("---> Write Completed")
                except serial.SerialException:
                    print ("error communicating while writing serial port: " + str(port_name))
                    retry = owner is None
                finally:
                    finish_meter_command(command, retry)
            elif send_meter_cmd_flag:
                print("cannot access serial port to send commands")    
        #time.sleep(0.1) 
        
    def meter_reader(self):       
        global restart_serial
        
        out = ""  # Preparing the out variable 
        try:
            if restart_serial == 0:                             
                if self.port.is_open:
                    try:                           
                        waiting = self.port.in_waiting
                        if waiting == 0:
                            time.sleep(0.01)
                            return
                        chunk = self.port.read(waiting).decode("utf-8", errors="ignore")
                        if not chunk:
                            time.sleep(0.01)
                            return
                        meter_protocol_monitor.feed(chunk)
                        buf = getattr(self, "_rx_buffer", "") + chunk
                        while "\n" in buf:
                            line, buf = buf.split("\n", 1)
                            if line:
                                Power_Data().get_power_data(line + "\n")
                        self._rx_buffer = buf if len(buf) <= 4096 else ""
                    except UnicodeDecodeError: # catch error and ignore it
                        print("Unicode decode error caught")  # will get this on CPU resets
                    except serial.SerialException:
                        # There is nothing
                        print("No Data waiting at serial port: " + str(port_name))
                        meter_protocol_monitor.fail_capture("Serial read failed during legacy capture")
                        restart_serial = 1      # restart serial_Rx thread to recover
                        return None
                    except TypeError as e:
                        restart_serial = 1      # restart serial_Rx thread to recover
                        print("Error communicating while reading serial port: " + str(port_name))
                        print(e)
                    else:
                        #print(out)
                        pass
                else:
                    time.sleep(0.05)
                    pass
            else:
                print("Cannot access serial port to read input data")
                restart_serial = 1      # restart serial_Rx thread to recover
        except serial.SerialException as e:
            print(" Error: Port access issue detected. Possibly disconnected USB cable.")
            print(" --> Shutting off comms. Hit \'On\' button to resume once problem is resolved. Actual error below:")                
            print(e)
            restart_serial = 1
        #time.sleep(0.1)

#
# __________  Process power meter received data ________________________________________________________________
#  Extracts data from either the Newtwork or Serial threads incoming messages 
#  
class Power_Data():
    #def __init__(self):
        #self.get_power_data(self, self.s_data)

    def get_power_data(self, s_data):
        global meter_data
        global meter_data_fl
        global meter_data2
        global meter_data_fl2
        global cal_flag
        global cal_response
        global cmd_flag
        global cmd_progress_response
        global FwdVal_Hi
        global FwdVal_Lo
        global RefVal_Hi
        global RefVal_Lo
        global Dis_OTRPS_Ch_flag
        global Inp_Val
        global PortA_Val
        global PortB_Val
        global PortC_Val
        global InputPort_pattern
        global PortA_pattern
        global PortB_pattern
        global PortC_pattern
        global PTT_IN_POLARITY_Val
        global PTT_OUT_POLARITY_Val
        global CW_KEY_OUT_POLARITY_val
        global PORTA_IS_PTT_Val
        global PORTB_IS_PTT_Val
        global PORTC_IS_PTT_Val
        global decoder_update_seq
        global TX_Status
        global TX_Status_Last

        try:            
            if s_data != '':
                #print("1  RAW DATA {}" .format(s_data))
                tempstr =  str(s_data).split('\r')
                #print("1  DATA HERE {}" .format(tempstr))
                if tempstr[0][0] == '>':   # Break out debug messages and skip processing
                    print("0 Dbg Msg = {}" .format(tempstr))    
                    return
                meter_data_tmp = tempstr[0].split(",")  # break comma separated values into a list
                #print("2 TMP raw str   = {}" .format(meter_data_tmp))
                if len(meter_data_tmp) >= 3:
                    meter_data[0] = meter_data_tmp[0]  
                    if meter_data_tmp[0] == myRig_meter_ID: 
                        if meter_data_tmp[1] == "150":   # Cal Table Dump Messages
                            #print("Cal Dump")
                            print("{}" .format(meter_data_tmp))
                        elif meter_data_tmp[1] == meter_protocol.VERSION_MESSAGE:
                            pass
                        elif meter_data_tmp[1] == "161":   # Cal progress message start
                            cal_flag = 1
                            FwdVal_Hi = meter_data_tmp[3]
                            FwdVal_Lo = meter_data_tmp[4]
                            RefVal_Hi = meter_data_tmp[5]
                            RefVal_Lo = meter_data_tmp[6]  
                            cal_response = (cal_response[0] + 1, "161", meter_data_tmp[2],
                                            meter_data_tmp[7] if len(meter_data_tmp) > 7 else "",
                                            tuple(meter_data_tmp[3:7]))
                            print("Voltages = ", meter_data_tmp)
                        elif meter_data_tmp[1] == "160":   # Cal progress message end
                            cal_flag = 0
                            cal_response = (cal_response[0] + 1, "160", meter_data_tmp[2],
                                            meter_data_tmp[7] if len(meter_data_tmp) > 7 else "",
                                            tuple(meter_data_tmp[3:7]))
                        elif meter_data_tmp[1] == "163":   # Cmd progress message start
                            cmd_flag = 1       
                            print(" -------------cmd flag = 1 -------------")                            
                        elif meter_data_tmp[1] == "162":   # Cmd progress message end
                            result = meter_data_tmp[7] if len(meter_data_tmp) == 8 else (
                                "" if len(meter_data_tmp) <= 7 else "INVALID_RESPONSE")
                            cmd_progress_response = (cmd_progress_response[0] + 1, result)
                            cmd_flag = 0                            
                            print(" -------------cmd flag = 0 -------------")
                        elif meter_data_tmp[1] == "173":   # real time PTT status
                            if TX_Status != meter_data_tmp[3]:
                                TX_Status = meter_data_tmp[3]       # only process changes
                                if TX_Status == "1":
                                    print(" -------------Changed to TX State  {}" .format(TX_Status))
                                else:
                                    print(" -------------Changed to RX State  {}" .format(TX_Status))                            
                        elif meter_data_tmp[1] == "172":   # Get Band Decoder Translation Mode Values resulting from Message to CPU #60
                            try:
                                decoder_values = [int(meter_data_tmp[i]) for i in
                                                  (2, 3, 4, 5, 6, 11, 12, 13, 14, 15, 16)]
                                patterns = [int(meter_data_tmp[i], 10) for i in range(7, 11)]
                                if any(not 0 <= pattern <= 255 for pattern in patterns):
                                    raise ValueError("custom pattern outside 0-255")
                            except (IndexError, ValueError) as error:
                                print("Invalid band decoder response: {}".format(error))
                                return
                            (Dis_OTRPS_Ch_flag, Inp_Val, PortA_Val, PortB_Val, PortC_Val,
                             PTT_IN_POLARITY_Val, PTT_OUT_POLARITY_Val, CW_KEY_OUT_POLARITY_val,
                             PORTA_IS_PTT_Val, PORTB_IS_PTT_Val, PORTC_IS_PTT_Val) = decoder_values
                            InputPort_pattern, PortA_pattern, PortB_pattern, PortC_pattern = meter_data_tmp[7:11]
                            with meter_command_lock:
                                decoder_update_seq += 1
                            print("Band Decoder Translation Mode Values from CPU = ", meter_data_tmp)
                        elif meter_data_tmp[1] == "171":   # voltage, current and temperature data
                            meter_data2 = meter_data_tmp  
                            #print(" HV, 14V, Curr and Temp Data = {}" .format(meter_data_tmp))      
                            for i in range(len(meter_data2)):                    
                                if isfloat(meter_data2[i]):                                                                    
                                    meter_data_fl2[i] = float(meter_data2[i])
                                else: # Not a float so zero fill the field
                                    meter_data_fl2[i] = 0.0             
                        elif meter_data_tmp[1] == "170":   # normal power data
                            meter_data = meter_data_tmp        
                            for i in range(len(meter_data)):                    
                                if isfloat(meter_data[i]):                                                                    
                                    meter_data_fl[i] = float(meter_data[i])
                                else: # Not a float so zero fill the field
                                    meter_data_fl[i] = 0.0
                            meter_data_fl[2] = float(meter_data[2][:-3])    # convert band label to a number.  Ideally would use a RegEx to split at the end of the numbers
                            if meter_data_fl[5] == 0 and cmd_flag != 1:
                                meter_data[3] = "0.0"          #  zero out the dBm values when F watts is zero
                                meter_data[4] = "0.0"
                            #print("{0:}    = {1:}" .format("3 ID Match Data ", meter_data))
                            #print("{0:} FLT= {1:}" .format("3 ID Match Data ", meter_data_fl))
                        else:                            
                            print(" Msg from meter = {}" .format(meter_data_tmp))
                            for i in range(len(meter_data)):
                                meter_data[i] = ""
                                meter_data_fl[i] = 0.0
                    else:  # No ID Match
                        #print("Non Matching Meter ID = ", meter_data[0])
                        #self.debug_meter_string("4 No ID Match   ")
                        #meter_data[0] = "NA"          # no meter ID match so tell the UI  
                        pass
                else:   # Not 8 Elements
                    s_data = ""
                    #self.debug_meter_string("5 Not 8 Elements")                    
                    #meter_data[0] = "NA"          # no meter ID match so tell the UI  
            else:
                #self.debug_meter_string("6 Empty String  ")
                meter_data[0] = "NA"          # no meter ID match so tell the UI  
        except:
                pass
        #time.sleep(0.001)

    def debug_meter_string(self, debug_msg):
        for i in range(len(meter_data)):
            meter_data[i] = ""
            meter_data_fl[i] = 0.0
        print("{0:}    = {1:}" .format(debug_msg, meter_data))
        print("{0:} FLT= {1:}" .format(debug_msg, meter_data_fl))
        
#
#_____________________________________________________________________________________________________________
# Used by the app to queue up a command to be sent the meter via either of the Network and Serial threads.
#
def claim_meter_command():
    global send_meter_cmd_flag, meter_command_owner, meter_command_inflight, meter_reset_claim_sequence
    with meter_command_lock:
        if not send_meter_cmd_flag or meter_command_inflight:
            return None
        command = (cmd, cmd_data, meter_command_owner)
        if cmd == "194" and meter_command_owner is not None and meter_command_owner is meter_reset_owner:
            meter_reset_claim_sequence = cmd_progress_response[0]
        send_meter_cmd_flag = False
        meter_command_owner = None
        meter_command_inflight = True
        return command


def discard_meter_command():
    global send_meter_cmd_flag, meter_command_owner
    with meter_command_lock:
        pending = send_meter_cmd_flag
        send_meter_cmd_flag = False
        meter_command_owner = None
        return pending


def finish_meter_command(command, retry=False):
    global send_meter_cmd_flag, cmd, cmd_data, meter_command_owner, meter_command_inflight
    name, data, owner = command
    with meter_command_lock:
        meter_command_inflight = False
        if retry and not send_meter_cmd_flag and owner is None and meter_reset_owner is None:
            cmd, cmd_data, meter_command_owner = name, data, owner
            send_meter_cmd_flag = True


decoder_update_seq = 0


def wait_meter_command_idle(timeout=0.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        with meter_command_lock:
            if not send_meter_cmd_flag and not meter_command_inflight:
                return True
        time.sleep(0.01)
    return False


def send_meter_cmd_reliable(cmd_str, cmd_data_str, timeout=0.5):
    wait_meter_command_idle(timeout)
    if not Send_Mtr_Cmds().send_meter_cmd(cmd_str, cmd_data_str, True):
        return False
    wait_meter_command_idle(timeout)
    return True


def request_decoder_values(timeout=0.6, retries=3):
    for _ in range(retries):
        with meter_command_lock:
            seq_before = decoder_update_seq
        if not send_meter_cmd_reliable("60", "", timeout=0.5):
            return False
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with meter_command_lock:
                if decoder_update_seq > seq_before:
                    return True
            time.sleep(0.02)
    print("Timed out waiting for band decoder values (msg 172) from meter")
    return False


def parse_custom_pattern(raw_text, label):
    text = str(raw_text).strip()
    if not text:
        raise ValueError(f"{label} custom pattern cannot be blank (enter 0x00-0xFF)")
    digits = text[2:] if text.lower().startswith("0x") else text
    if not digits or any(char not in "0123456789abcdefABCDEF" for char in digits):
        raise ValueError(f"{label} custom pattern must be hexadecimal (0x00-0xFF)")
    try:
        value = int(digits, 16)
    except ValueError as error:
        raise ValueError(f"{label} custom pattern must be hexadecimal (0x00-0xFF)") from error
    if not 0 <= value <= 255:
        raise ValueError(f"{label} custom pattern must be between 0x00 and 0xFF")
    return str(value)


def format_custom_pattern(value):
    return f"0x{int(value):02X}"


def apply_decoder_globals_to_editor(editor):
    editor.CustomInp.set(format_custom_pattern(InputPort_pattern))
    editor.CustomA.set(format_custom_pattern(PortA_pattern))
    editor.CustomB.set(format_custom_pattern(PortB_pattern))
    editor.CustomC.set(format_custom_pattern(PortC_pattern))
    editor.BDec_In.set(Inp_Val)
    editor.BDec_A.set(PortA_Val)
    editor.BDec_B.set(PortB_Val)
    editor.BDec_C.set(PortC_Val)
    editor.Dis_OTRPS_Ch.set(Dis_OTRPS_Ch_flag)
    editor.PTT_IN_pol.set(PTT_IN_POLARITY_Val)
    editor.PTT_OUT_pol.set(PTT_OUT_POLARITY_Val)
    editor.CW_KEY_OUT_pol.set(CW_KEY_OUT_POLARITY_val)
    editor.PORTA_IS_PTT_var.set(PORTA_IS_PTT_Val)
    editor.PORTB_IS_PTT_var.set(PORTB_IS_PTT_Val)
    editor.PORTC_IS_PTT_var.set(PORTC_IS_PTT_Val)
    with meter_command_lock:
        editor._last_decoder_seq = decoder_update_seq


class Send_Mtr_Cmds():
    def send_meter_cmd(self, cmd_str, cmd_data_str, direct_cmd, reset_owner=None):
        with meter_command_lock:
            if ((meter_reset_owner is not None and meter_reset_owner is not reset_owner) or
                    (reset_owner is not None and
                     (meter_reset_owner is not reset_owner or send_meter_cmd_flag or meter_command_inflight))):
                print("Meter command rejected while factory reset is active or the command slot is busy")
                return False
            return self._send_meter_cmd(cmd_str, cmd_data_str, direct_cmd, reset_owner)

    def _send_meter_cmd(self, cmd_str, cmd_data_str, direct_cmd, reset_owner):
        # cmd is type chr to be converted to byte
        # direct_cmd is BOOL to specify if it is a direct command such as button push for 144 
        #    vs a UDP freqwuency which can vary in a range
        # direct_cmd is True to do a direct command
        # since serial and network and GUI are seperate threads, using a semaphore to specify that
        #   a command is waitng to go out.  The serial thread will pick it up when there is time between receives

        global send_meter_cmd_flag
        global cmd
        global cmd_data
        global meter_command_owner
        if meter_protocol_monitor.is_capturing():
            meter_protocol_monitor.fail_capture("A meter command was requested during legacy capture")
            print("Meter command rejected during legacy capture")
            return False

        # parse the frequency passed to call specific band command byte to be sent by another function
        #print("Meter Cmd Order is to " + str(cmd))
        if direct_cmd == True:              
            cmd = cmd_str           # now handle direct bands change commands
            cmd_data = cmd_data_str     # set data value if any. 
            #print(" ******> Direct cmd byte = " + str(cmd))
            print("meter cmd={} cmd2={}" .format(cmd, cmd_data))
        else:            
            cmd_data = 0        # data value always zero for band change commands
            band = int(cmd_str)           # non direct band change commands, usually from sources like WSJT-X where a frequency is provided rather than specific band info.
            if band < 4:
                cmd = "230"
            elif 3 < band < 5:
                cmd = "231"
            elif 4 < band < 6:
                cmd = "232"
            elif 5 < band < 8:
                cmd = "233"
            elif 7 < band < 11:
                cmd = "234"
            elif 10 < band < 15:
                cmd = "235"
            elif 14 < band < 19: 
                cmd = "236"
            elif 18 < band < 22: 
                cmd = "237"
            elif 21 < band < 25: 
                cmd = "238"
            elif 24 < band < 28: 
                cmd = "239"
            elif 27 < band < 50: 
                cmd = "240"
            elif 49 < band < 70:
                cmd = "241"
            elif 69 < band < 200:
                cmd = "242"
            elif 199 < band < 300:
                cmd = "243"
            elif 299 < band < 600:
                cmd = "244"
            elif 599 < band < 1000:
                cmd = "245"
            elif 999 < band < 2000: 
                cmd = "246"
            elif 1999 < band < 3000: 
                cmd = "247"
            elif 2999 < band < 4000: 
                cmd = "248"
            elif 3999 < band < 8000: 
                cmd = "249"
            elif band > 7999: 
                cmd = "250"
            else: 
                pass                    # in case we add more
        send_meter_cmd_flag = True
        meter_command_owner = reset_owner
        return True
        #time.sleep(0.0001)

# # # _____________________Window Frame Handler for the GUI and managing starting and stopping._____________________________
# # #                       
class App(tk.Frame):
    STRIDE = 8
    DELAY = 100

    def __init__(self, master: tk.Tk):
        # Call superclass constructor
        super().__init__(master)
        self.serial_rx = None
        #self.WSJTX_Decode = WSJTX_Decode()
        #self.WSJTX_Decode = None
        self.udp_meter = None
        self.udp_rotor = None
        #self.grid()
        self.pack_propagate(False) # don't shrink
        self.pack(fill=BOTH, expand=1)
        self.createWidgets()
        self.update()
        self.last_window_position = [self.master.winfo_x(), self.master.winfo_y()]
        master.protocol("WM_DELETE_WINDOW", self.exit_protocol)
        self.protocol_started_at = time.monotonic()
        self.protocol_notice = None
        master.after(1000, self.check_meter_protocol)
        print(threading.enumerate())

    def check_meter_protocol(self):
        state, version, firmware, seen = meter_protocol_monitor.status()
        notice = (state, version, firmware, seen)
        if state == "mismatch" and notice != self.protocol_notice:
            self.protocol_notice = notice
            tkinter.messagebox.showerror(
                "Meter protocol mismatch",
                f"Meter firmware {firmware} uses protocol {version}; this desktop expects "
                f"protocol {meter_protocol.PROTOCOL_VERSION}. Verify compatibility before using controls.",
                parent=self.master)
        elif state == "invalid" and notice != self.protocol_notice:
            self.protocol_notice = notice
            tkinter.messagebox.showerror("Meter protocol", "The meter sent an invalid protocol response.",
                                         parent=self.master)
        elif (state == "unknown" and seen and time.monotonic() - self.protocol_started_at >= 5
              and notice != self.protocol_notice):
            self.protocol_notice = notice
            if tkinter.messagebox.askyesno(
                    "Meter version unknown",
                    "The meter did not report a protocol version. It may be pre-3.0, released 3.0, "
                    "or the response may have been lost. If you have independently confirmed it is "
                    "pre-3.0, capture its available settings before upgrading?",
                    parent=self.master):
                self.backup_legacy_meter()
        elif (state == "unknown" and not seen and time.monotonic() - self.protocol_started_at >= 5
              and notice != self.protocol_notice and
              ((self.serial_rx is not None and self.serial_rx.is_alive()) or
               (self.udp_meter is not None and self.udp_meter.is_alive()))):
            self.protocol_notice = notice
            tkinter.messagebox.showwarning(
                "Meter version unknown",
                "No meter response was received. The firmware version is unknown; "
                "check the connection and meter ID.", parent=self.master)
        self.master.after(1000, self.check_meter_protocol)

    def backup_legacy_meter(self):
        title = "Legacy meter capture"
        state, _, _, seen = meter_protocol_monitor.status()
        worker = self.serial_rx if comms is True else self.udp_meter if comms is None else None
        if worker is None or not worker.is_alive():
            tkinter.messagebox.showerror(title, "Start the meter connection (UDP or USB) first.",
                                         parent=self.master)
            return
        if comms is None and worker.legacy_sock is None:
            tkinter.messagebox.showerror(
                title, f"Cannot listen for older meter replies on UDP port {LEGACY_METER_LISTEN_PORT}: "
                f"{worker.legacy_socket_error}. Close the application using that port and restart UDP.",
                parent=self.master)
            return
        if state != "unknown" or not seen or time.monotonic() - self.protocol_started_at < 5:
            tkinter.messagebox.showerror(title, "Legacy capture requires a responding meter with an unknown version.",
                                         parent=self.master)
            return
        if not tkinter.messagebox.askyesno(
                title, "Have you independently confirmed this meter has pre-3.0 firmware?\n\n"
                "This reads its live calibration table and current-band decoder report. Values are "
                "rounded; other settings and band patterns are missing. It is not a full EEPROM backup.",
                parent=self.master):
            return
        path = asksaveasfilename(parent=self.master, title="Save partial legacy meter report",
                                 defaultextension=".json",
                                 filetypes=[("JSON files", "*.json"), ("All files", "*")],
                                 confirmoverwrite=False)
        if not path:
            return
        with meter_command_lock:
            started = (meter_reset_owner is None and not send_meter_cmd_flag and
                       not meter_command_inflight and meter_protocol_monitor.begin_capture())
        if not started:
            tkinter.messagebox.showerror(title, "Meter is busy or its version changed; retry.",
                                         parent=self.master)
            return
        worker.request_legacy_capture(meter_protocol_monitor.capture_token())
        self.master.after(100, self._poll_legacy_capture, path, time.monotonic() + 15, worker)

    def _poll_legacy_capture(self, path, deadline, worker):
        title = "Legacy meter capture"
        try:
            report = meter_protocol_monitor.capture_result()
            if report is None:
                if not worker.is_alive() or time.monotonic() >= deadline:
                    raise ValueError("Incomplete report or meter connection lost")
                self.master.after(100, self._poll_legacy_capture, path, deadline, worker)
                return
            legacy_meter_backup.save(path, myRig_meter_ID, report)
        except (OSError, ValueError) as error:
            meter_protocol_monitor.end_capture()
            tkinter.messagebox.showerror(title, f"Capture failed: {error}\n\n"
                                         "Any new file may be incomplete or unverified.", parent=self.master)
            return
        meter_protocol_monitor.end_capture()
        tkinter.messagebox.showinfo(title, f"Partial legacy report saved to:\n{path}\n\n"
                                    "It is not a full backup and cannot yet be restored automatically.",
                                    parent=self.master)

    def exit_protocol(self):
        # Will be called when the main window is closed
        # It should close the serial port if it has not
        # been previously closed
        #global comms

        #if comms:
        #if ser.isOpen() == True:                
        if cancel_factory_reset():
            print("Factory reset cancelled on exit; any transmitted command has an unknown outcome")
        meter_panel.close_all_panels(APP_DIR)
        save_window_position(self.master, self.last_window_position)
        if self.serial_rx:
            self.serial_rx.stop()
        #if self.wsjtx_decode:
        #    self.wsjtx_decode.stop() 
        if self.udp_meter:
            self.udp_meter.stop() 
        if self.udp_rotor:
            self.udp_rotor.stop()
            self.udp_rotor.join(timeout=0.5)
                    
        self.master.destroy()  # Destroy root window
        self.master.quit()  # Exiting the main loop
        #print(thread_names)
        #sys.exit(" sys exit called")

    #---- Create the GUI Layout ----
    def createWidgets(self):
        global meter_data
        global meter_data_fl
        global meter_data2
        global meter_data_fl2
        global restart_serial
        global own_call

        self.btn_font = tkFont.Font(family="Helvetica", size=10, weight='bold')

        self.QUIT = tk.Button(self,
                                    text = format("ON"),
                                    font = self.btn_font,
                                    relief = tk.RIDGE,
                                    fg = "black",
                                    padx = 4,
                                    #state='disabled',
                                    command = self.comm)     # Will call the comms procedure to toggle all comms 
        self.QUIT.place(x=6, y=0, bordermode=OUTSIDE, height=20, width=42) 
        if restart_serial:
            self.QUIT.configure(fg='black', bg="light grey") 
        else:
            self.QUIT.configure(fg='white', bg="red") 
        if comms == None:
            self.QUIT.configure(text="WAIT", fg='grey35', bg="light grey")

        self.feat_btn = tk.Button(
            self,
            text="Web/Cfg",
            command=lambda: device_features.open_meter_features_dialog(
                self.master, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO),
            fg='black',
            font=('Helvetica', 9, 'bold'),
            padx=1,
            state='normal',
        )
        self.feat_btn.place(x=50, y=0, bordermode=OUTSIDE, height=20, width=68)

        self.bands_btn = tk.Button(
            self,
            text="Bands...",
            command=self.open_band_selector,
            fg='black',
            font=('Helvetica', 9, 'bold'),
            padx=2,
            state='normal',
        )
        self.bands_btn.place(x=120, y=0, bordermode=OUTSIDE, height=20, width=60)

        #  Voltage, Current and Temp
        self.hv = tk.Label(self, text=' HV:',font=('Helvetica', 10, 'bold'))
        self.hv.configure(font=self.btn_font)
        self.hv.place(x=314, y=0, bordermode=OUTSIDE, height=20, width=28)

        self.hv_a = tk.Label(self, text=' ', font=('Helvetica', 10, 'bold'))
        self.hv_a.configure(fg='yellow', bg="black", pady = 0)  
        self.hv_a.place(x=342, y=0, bordermode=OUTSIDE, height=20, width=36)

        self.v14 = tk.Label(self, text='12V:',font=('Helvetica', 10, 'bold'))
        self.v14.configure(font=self.btn_font)
        self.v14.place(x=384, y=0, bordermode=OUTSIDE, height=20, width=32)

        self.v14_a = tk.Label(self, text=' ', font=('Helvetica', 10, 'bold'))
        self.v14_a.configure(fg='yellow', bg="black", pady = 0)          
        self.v14_a.place(x=416, y=0, bordermode=OUTSIDE, height=20, width=36)
 
        self.curr = tk.Label(self, text='Amps:',font=('Helvetica', 10, 'bold'))
        self.curr.configure(font=self.btn_font)
        self.curr.place(x=458, y=0, bordermode=OUTSIDE, height=20, width=42)
       
        self.curr_a = tk.Label(self, text=' ', font=('Helvetica', 10, 'bold'))
        self.curr_a.configure(fg='yellow', bg="black", pady = 0)          
        self.curr_a.place(x=500, y=0, bordermode=OUTSIDE, height=20, width=36)
        
        self.temperature = tk.Label(self, text='T:',font=('Helvetica', 10, 'bold'))
        self.temperature.configure(font=self.btn_font)
        self.temperature.place(x=542, y=0, bordermode=OUTSIDE, height=20, width=18)

        self.temperature_a = tk.Label(self, text=' ', font=('Helvetica', 10, 'bold'))
        self.temperature_a.configure(fg='yellow', bg="black", pady = 0)          
        self.temperature_a.place(x=560, y=0, bordermode=OUTSIDE, height=20, width=56)
        
        #This label is just a buffer to prevent the SWR value from touching the right edge of a resized window
        self.spacer3 = tk.Label(self, text=' ', font=('Helvetica', 10, 'bold'))
        self.spacer3.place(x=616, y=0, bordermode=OUTSIDE, height=20, width=8)
        
        # Fill in text label to help identify multiple meters.  Text not needed for 1 meter usage
        self.spacer4 = tk.Label(self, text='  ', font=('Helvetica', 10, 'bold'))
        self.spacer4.place(x=0, y=22, bordermode=OUTSIDE, height=20, width=6)
               
        self.meter_id_l = tk.Label(self, text='Radio:',font=('Helvetica', 10, 'bold'),pady=0,anchor="w", relief=tk.FLAT, borderwidth=1)  #, width=21)
        self.meter_id_l.configure(font=self.btn_font)
        self.meter_id_l.place(x=6, y=22, bordermode=OUTSIDE, height=20, width=44) 

        self.meter_id_f = tk.Label(self, text='           ',font=('Helvetica', 10, 'bold'),pady=0,anchor="w", relief=tk.FLAT, borderwidth=1)  #, width=21)
        self.meter_id_f.configure(font=self.btn_font)
        self.meter_id_f.place(x=50, y=22, bordermode=OUTSIDE, height=20, width=64) 
 
        self.band_l = tk.Label(self, text='Band:',font=('Helvetica', 10, 'bold'),padx = 2,pady = 0, anchor="w", width=6)
        self.band_l.configure(font=self.btn_font)
        self.band_l.place(x=116, y=22, bordermode=OUTSIDE, height=20, width=40)  
        
        self.band_f = tk.Label(self, text='%7s' % "       ",font=('Helvetica', 10, 'bold'),padx = 4,pady = 0, anchor="w", width=7)
        self.band_f.configure(font=self.btn_font)
        self.band_f.place(x=156, y=22, bordermode=OUTSIDE, height=20, width=62)
         
        self.F_Watts_f = tk.Label(self, text='FWD:', font=('Helvetica', 12, 'bold'),anchor="e",width=5)
        self.F_Watts_f.configure(font=self.btn_font, pady = 0)          
        self.F_Watts_f.place(x=222, y=22, bordermode=OUTSIDE, height=20, width=38) 

        self.F_Watts_a = tk.Label(self, text=' ', font=('Helvetica', 12, 'bold'),anchor="e", width=7)
        self.F_Watts_a.configure(fg='yellow', bg="black", pady = 0)          
        self.F_Watts_a.place(x=260, y=22, bordermode=OUTSIDE, height=20, width=54)  

        self.F_dBm_f = tk.Label(self, text='(00.0dBm) ', font=('Helvetica', 9, 'bold'),anchor="w", pady=2, width=9)
        self.F_dBm_f.configure(fg='cyan', bg="black")
        self.F_dBm_f.place(x=314, y=22, bordermode=OUTSIDE, height=20, width=72)  
        
        self.R_Watts_f = tk.Label(self, text='REF:', font=('Helvetica', 12, 'bold'),anchor="e",width=5)
        self.R_Watts_f.configure(font=self.btn_font, pady = 0)        
        self.R_Watts_f.place(x=390, y=22, bordermode=OUTSIDE, height=20, width=36)

        self.R_Watts_a = tk.Label(self, text=' ', font=('Helvetica', 12, 'bold'),anchor="e",width=5)
        self.R_Watts_a.configure(fg='yellow', bg="black", pady = 0)        
        self.R_Watts_a.place(x=426, y=22, bordermode=OUTSIDE, height=20, width=50)

        self.R_dBm_f = tk.Label(self, text='(00.0dBm) ', font=('Helvetica', 9, 'bold'),anchor="w", pady=2, width=9)
        self.R_dBm_f.configure(fg='cyan', bg="black")
        self.R_dBm_f.place(x=476, y=22, bordermode=OUTSIDE, height=20, width=72)

        self.SWR_f = tk.Label(self, text='SWR:', font=('Helvetica', 12, 'bold'),pady=0,anchor="w",width = 5)
        self.SWR_f.configure(font=self.btn_font)
        self.SWR_f.place(x=548, y=22, bordermode=OUTSIDE, height=20, width=38)

        self.SWR_a = tk.Label(self, text=' ', font=('Helvetica', 12, 'bold'),pady=0,anchor="e",width = 3)
        self.SWR_a.configure(font=self.btn_font)
        self.SWR_a.place(x=586, y=22, bordermode=OUTSIDE, height=20, width=34)
        
        #This label is just a buffer to prevent the SWR value from touching the right edge of a resized window
        self.SWR_s = tk.Label(self, text=' ', font=('Helvetica', 12, 'bold'),pady=0,anchor="e",width = 0)
        self.SWR_s.configure(font=self.btn_font)
        self.SWR_s.place(x=618, y=22, bordermode=OUTSIDE, height=20, width=6)
        #
        #--------------------------------------------------------------------------------------------------
        # Third row if rotator control is enabled
        #
        if ROTOR_ENABLE == 1:
            self.AZ_lbl = tk.Label(self, text='Rotator:', font=('Helvetica', 12, 'bold'),pady=0,anchor="w",width = 5)
            self.AZ_lbl.configure(font=self.btn_font)
            self.AZ_lbl.place(x=6, y=44, bordermode=OUTSIDE, height=20, width=56)

            self.AZ = tk.Label(self, text=' ', font=('Helvetica', 12, 'bold'),anchor="w", width=7)
            self.AZ.configure(fg='light green', bg="black", pady = 0)          
            self.AZ.place(x=62, y=44, bordermode=OUTSIDE, height=20, width=274)  
            
            b_x = 340
            b_width = 38
            self.rotorCCW = tk.Button(self)
            self.rotorCCW["text"] = "CCW"
            self.rotorCCW["command"] = self.rotor_CCW  # Jump to Band X
            self.rotorCCW.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotorCCW.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 

            b_x += b_width
            self.rotorCW = tk.Button(self)
            self.rotorCW["text"] = "CW"
            self.rotorCW["command"] = self.rotor_CW  # Jump to Band X
            self.rotorCW.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotorCW.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
    
            b_x += b_width
            b_width = 40  
            self.rotor_stop = tk.Button(self)
            self.rotor_stop["text"] = "STOP"
            self.rotor_stop["command"] = self.rotor_STOP  # Jump to Band X
            self.rotor_stop.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_stop.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
            
            b_x += b_width
            b_width = 20
            self.rotor_Preset_1 = tk.Button(self)
            self.rotor_Preset_1["text"] = "1"
            self.rotor_Preset_1["command"] = lambda: self.rotor_Preset("1")  # Jump to Band X
            self.rotor_Preset_1.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_1.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_2 = tk.Button(self)
            self.rotor_Preset_2["text"] = "2"
            self.rotor_Preset_2["command"] = lambda: self.rotor_Preset("2")  # Jump to Band X
            self.rotor_Preset_2.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_2.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 

            b_x += b_width       
            self.rotor_Preset_3 = tk.Button(self)
            self.rotor_Preset_3["text"] = "3"
            self.rotor_Preset_3["command"] = lambda: self.rotor_Preset("3")  # Jump to Band X
            self.rotor_Preset_3.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_3.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_4 = tk.Button(self)
            self.rotor_Preset_4["text"] = "4"
            self.rotor_Preset_4["command"] = lambda: self.rotor_Preset("4")  # Jump to Band X
            self.rotor_Preset_4.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_4.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_5 = tk.Button(self)
            self.rotor_Preset_5["text"] = "5"
            self.rotor_Preset_5["command"] = lambda: self.rotor_Preset("5")  # Jump to Band X
            self.rotor_Preset_5.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_5.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_6 = tk.Button(self)
            self.rotor_Preset_6["text"] = "6"
            self.rotor_Preset_6["command"] = lambda: self.rotor_Preset("6")  # Jump to Band X
            self.rotor_Preset_6.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_6.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_7 = tk.Button(self)
            self.rotor_Preset_7["text"] = "7"
            self.rotor_Preset_7["command"] = lambda: self.rotor_Preset("7")  # Jump to Band X
            self.rotor_Preset_7.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_7.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
        
            b_x += b_width
            self.rotor_Preset_8 = tk.Button(self)
            self.rotor_Preset_8["text"] = "8"
            self.rotor_Preset_8["command"] = lambda: self.rotor_Preset("8")  # Jump to Band X
            self.rotor_Preset_8.configure(fg='black',font=self.btn_font, padx=1, state='normal')
            self.rotor_Preset_8.place(x=b_x, y=44, bordermode=OUTSIDE, height=20, width=b_width) 
            
            self.rotor_STOP()
      
        self.update_label() 
        #time.sleep(0.001)

    # Update GUI text fields with Serial Data from power meter and maybe other places later 
    def update_label(self):
        global restart_serial    
        global own_call    
        global heartbeat_timer
        global last_freq
        global meter_data
        global myRig_meter_ID
        global myRig
        global rotor_data
        global TX_Status

        if myRig and (meter_data[0] == "" or myRig_meter_ID == meter_data[0]):
            ID = myRig[:station_profiles.MAX_PROFILE_NAME_LEN]
        elif own_call == "":
            ID = meter_data[0]
        elif heartbeat_timer < 200:        # updates every update cycle per .after setpoint.  Typical every 1/4 second.
            ID = own_call   # put something interesting up if network on.
            if heartbeat_timer == 199:      # set to at least 1 less than the if test above
                print(" * WSJ-TX Heartbeat_timer expiring at {}" .format(heartbeat_timer))     # post up the event for FYI
                own_call = ""
                last_freq = ""          # reset when no valid data arriving
            heartbeat_timer += 1        # increment Watchdog counter. Itis reset with every heartbeat received message in WSJTX_Decode thread.
        else:
            ID = meter_data[0]
        self.meter_id_f.configure(text=ID[:station_profiles.MAX_PROFILE_NAME_LEN], width=8)
        
        if comms is None:
            if TX_Status == "1":
                self.QUIT.configure(text="TX", bg="red", fg="white")
            elif meter_data[2] != "" or meter_data2[2] != "":
                self.QUIT.configure(text="RX", bg="green", fg="white")
            else:
                self.QUIT.configure(text="WAIT", bg="light grey", fg="grey35")
        
        curr_band = meter_data[2]
        if curr_band == "":         # if blank then the meter is disconnected or turned off.  Instead post up WSJTX data if avaialble            
            curr_band = last_freq  
            self.band_f.configure(text='%7s Net' % curr_band, anchor="e", fg="cyan",bg="black", pady=1, width=7)  # band Value
        else:
            self.band_f.configure(text='%7s' % curr_band, anchor="e", fg="yellow",bg="black", pady=1, width=7)  # band Value

        self.F_Watts_f.configure(text=' FWD:', anchor="w", width=5)               
        self.R_Watts_f.configure(text='  REF:', anchor="w", width=5)        
        
        if curr_band != "HF":       #  HF band is a "dummy" band to show it is not active 
            # Place "NA" in the power fields because sensors are not used or not connected (Band decoder role only).
            if (HIDE_POWER_INFO != 0):   # Only show Ref Power when HIDE is 0
                self.R_Watts_a.configure(text='  NA  ', width=6)
            else:
                self.R_Watts_a.configure(text='{0:6.1f}W' .format(meter_data_fl[6]), width=6)    
            
            if (HIDE_POWER_INFO < 2):   #  Only show Fwd Power when HIDE is 0 or 1
                if meter_data_fl[5] < 1.0:
                    meter_data_fl[5] = meter_data_fl[6] = 0.0  # zero out values less then minimum detectable by meter
                    meter_data[3] =  meter_data[4] = '0.0'   # also do the dBm values               
                    self.F_Watts_a.configure(text='{0:4.1f}W' .format(meter_data_fl[5]), width=7)                        
                elif meter_data_fl[5] > 9999:   # limit to under 10KW (9999.1W)
                    self.F_Watts_a.configure(text='*OVER* ', width=7)              
                elif meter_data_fl[5] > 99.9:
                    self.F_Watts_a.configure(text='{0:4.0f}W' .format(meter_data_fl[5]), width=7)      
                else:
                    self.F_Watts_a.configure(text='{0:4.1f}W' .format(meter_data_fl[5]), width=7)    
                #self.R_Watts_a.configure(text='{0:6.1f}W' .format(meter_data_fl[6]), width=6)    
            else:    # Place "NA" in the power fields because sensors are not used or not connected (Band decoder role only).
                self.F_Watts_a.configure(text='   NA  ', width=7)
                
            if HIDE_POWER_INFO >= 2:
                self.F_dBm_f.configure(text='(     dBm)', anchor="e")
            else:
                self.F_dBm_f.configure(text='(%6sdBm)' % meter_data[3], anchor="e")
            if HIDE_POWER_INFO != 0:
                self.R_dBm_f.configure(text='(     dBm)', anchor="e")
            else:
                self.R_dBm_f.configure(text='(%6sdBm)' % meter_data[4], anchor="e")
            self.hv_a.configure(text='%4s' % meter_data2[2], anchor="e")
            self.v14_a.configure(text='%4s' % meter_data2[3], anchor="e")
            self.curr_a.configure(text='%4s' % meter_data2[4], anchor="e") 
            self.temperature_a.configure(text='%4sF' % meter_data2[5], anchor="e")            

        else:           
            self.F_Watts_a.configure(text='   NA  ', width=7)
            self.F_dBm_f.configure(text='(     dBm)', anchor="e")  
            self.R_Watts_a.configure(text='  NA  ', width=6)
            self.R_dBm_f.configure(text='(     dBm)', anchor="e")  
            self.hv_a.configure(text='%4s' % meter_data2[2], anchor="e")
            self.v14_a.configure(text='%4s' % meter_data2[3], anchor="e")
            self.curr_a.configure(text='%4s' % meter_data2[4], anchor="e") 
            self.temperature_a.configure(text='%4sF' % meter_data2[5], anchor="e")

        swr = meter_data_fl[7]
        if swr ==  0.0 or HIDE_POWER_INFO != 0:
            self.SWR_a.configure(text='NA  ',font=('Helvetica', 12, 'bold'), bg="grey94", fg="black", width=4)   # not transmitting
        else:       
            if swr > 9.9:
                self.SWR_a.configure(text='OVR', font=('Helvetica', 12, 'bold'), bg="red", fg="black", width=4)      
            elif swr > 3.0:
                self.SWR_a.configure(text='{0:4.1f}  ' .format(swr), font=('Helvetica', 12, 'bold'), bg="red", fg="black", width=4) 
            else:
                self.SWR_a.configure(text='{0:4.1f}  ' .format(swr), font=('Helvetica', 12, 'bold'), bg="light green", fg="black", width=4) 

        if ROTOR_ENABLE == 1:
            text = "Rotator busy" if rotor_busy else '{} deg    {}'.format(rotor_data[10], rotor_action[0])
            self.AZ.configure(text=text, anchor="w")
            #self.AZ_action.configure(text='{}W' .format(rotor_action), width=6)


        # check if the serial is open and update button to warn user if it is closed and not supposed to be
        if restart_serial:
            self.comm()
            self.QUIT.configure(fg='white', bg="red")             
            restart_serial = 0   

        self.meter_id_f.after(50, self.update_label)  # refresh the live data display in the GUI window

    def open_band_selector(self):
        meter_panel.open_band_selector(
            self.master,
            f"Select Band — Meter ID={myRig_meter_ID}",
            on_select=lambda code, _lbl: Send_Mtr_Cmds().send_meter_cmd(code, "", True),
            current_band=meter_data[2],
            get_current_band=lambda: meter_data[2],
        )
    
    # These functions are called by a button to do something with the power meter such as change cal sets for a new band

    def get_cal_table(self):
        rx = Send_Mtr_Cmds()
        print("Get the meter's calibation table")
        # Write command to change meter scale and change meter face to Watts
        rx.send_meter_cmd("252", "", True)          # Direct Cm is True to send the 2 bytes out direct.  WSJTX calls with False set.
        #rx.send_meter_cmd("247", "1", True)          # 192 is Disable WD to cause reset in 50 seconds
       
    def change_band(self):
        rx = Send_Mtr_Cmds()
        #print("Go to Next Band ")
        print("Reset via Watchdog Timeout 45sec")
        # Write command to change Band
        #rx.send_meter_cmd("254","", True)
        # Temp command to stop watchdog timer and cause a power cycle
        rx.send_meter_cmd("192","1", True)

    def Toggle_UDP_data_out(self): 
        rx = Send_Mtr_Cmds()
        print("Toggle UDP Power and Voltage Data output stream")
        # Write command to change meter face to SWR
        rx.send_meter_cmd("52","2", True)

    def enable_ENET(self):
        rx = Send_Mtr_Cmds()
        print("Toggle Ethernet ON/OFF")
        # Write command to slow data rate output from meter
        rx.send_meter_cmd("53","2", True)
        
    def band_10g(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 10GHz Band ")
        rx.send_meter_cmd("250","", True)
        
    def band_5700(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 5.7GHz Band ")
        rx.send_meter_cmd("249","", True)
        
    def band_3400(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 3.4GHz Band ")
        rx.send_meter_cmd("248","", True)
        
    def band_2300(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 2.3GHz Band ")
        # Write command to jump to band 6
        rx.send_meter_cmd("247","", True)
        
    def band_1296(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 1296MHz Band ")
        # Write command to jump to band 5
        #rx.send_meter_cmd("246","", True)
        rx.send_meter_cmd("246","", True)
        
    def band_902(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 902MHz Band ")
        # Write command to jump to band 4
        rx.send_meter_cmd("245","", True)

    def band_432(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 432MHz Band ")
        # Write command to jump to band 3
        rx.send_meter_cmd("244","", True)

    def band_222(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 222MHz Band ")
        # Write command to jump to band 2
        rx.send_meter_cmd("243","", True)

    def band_144(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 144MHz Band ")
        # Write command to jump to band 1
        rx.send_meter_cmd("242","", True)
    
    def band_50(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 50MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("241","", True)
    
    def band_10(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 28MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("240","", True)
        
    def band_12(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 24MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("239","", True)
    
    def band_15(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 21MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("238","", True)
        
    def band_17(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 18MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("237","", True)    
        
    def band_20(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 14MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("236","", True)
        
    def band_30(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 10MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("235","", True)
            
    def band_40(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 7MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("234","", True)
            
    def band_60(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 5MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("233","", True)    
    
    def band_80(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 3.5MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("232","", True)
        
    def band_160(self):
        rx = Send_Mtr_Cmds()
        print("Jump to 1.8MHz Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("231","", True)
        
    def band_HF(self):
        rx = Send_Mtr_Cmds()
        print("Jump to HF (Generic) Band ")
        # Write command to jump to band 0
        rx.send_meter_cmd("230","", True)

    def rotor_CCW(self):
        print("Move rotor CCW up to limits")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data
        send_rotor_cmd_flag = True
        rotor_cmd = "230"
        rotor_cmd_data = ""

    def rotor_CW(self):
        print("Move rotor CCW up to limits")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data
        send_rotor_cmd_flag = True
        rotor_cmd = "231"
        rotor_cmd_data = ""

    def rotor_CCW_GOTO(self):
        print("Move rotor CCW up to heading")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data 
        send_rotor_cmd_flag = True       
        rotor_cmd = "240"
        rotor_cmd_data = "40"
    
    def rotor_CW_GOTO(self):
        print("Move rotor CCW up to heading")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data 
        send_rotor_cmd_flag = True               
        rotor_cmd = "241"
        rotor_cmd_data = "165"
        
    def rotor_Preset(self, preset_num):
        print("Move rotor to Preset (0-9)")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data  
        send_rotor_cmd_flag = True              
        rotor_cmd = "254"
        rotor_cmd_data = preset_num
    
    def rotor_STOP(self):        
        print("STOP rotor")
        global send_rotor_cmd_flag
        global rotor_cmd
        global rotor_cmd_data  
        send_rotor_cmd_flag = True              
        rotor_cmd = "242"
        rotor_cmd_data = ""

    def comm(self):         # toggle Serial port (only) if on or off, do noting if neither (started up with out a serial port for example)
        global comms
        global meter_data
        global meter_data_fl
        if comms == True:
            if self.serial_rx is None:
                comms = False
                self.QUIT.configure(text="Off", fg='black', bg="light grey")
                tkinter.messagebox.showerror("Serial communication", "Serial worker is unavailable.")
                return
            # Closing comms   - do not call this if they are already off!
            comms = False
            self.QUIT.configure(text = format("Off"))
            self.QUIT.configure(fg='black', bg="light grey")           
            self.serial_rx.stop()
            self.serial_rx.join()
            self.serial_rx = None
            #  Zero Out Serial Data
            for i in range(len(meter_data)):
                meter_data[i] = ""
                meter_data_fl[i] = 0
            print(" Serial thread stopped ")
        elif comms == False:
            if ser is None:
                tkinter.messagebox.showerror("Serial communication", "Serial port is unavailable.")
                return
            meter_protocol_monitor.reset(myRig_meter_ID)
            self.protocol_started_at = time.monotonic()
            self.protocol_notice = None
            comms = True
            self.QUIT.configure(text = format("On"))
            self.QUIT.configure(fg="black", bg="green")
            self.serial_rx = Serial_RxTx(ser)
            try:
                self.serial_rx.start()
            except RuntimeError:
                self.serial_rx.stop()
                self.serial_rx = None
                comms = False
                self.QUIT.configure(text="Off", fg='black', bg="light grey")
                raise
            print(" Serial thread started ")
        elif comms == None:         # ethernet option to serial.  UDP_Meter or Serial, only one should be enabled at a time.
            print(" main loop starting up UDP!")
            if not self.udp_meter or not self.udp_meter.is_alive():
                meter_protocol_monitor.reset(myRig_meter_ID)
                self.protocol_started_at = time.monotonic()
                self.protocol_notice = None
                self.udp_meter = UDP_Meter()
                try:
                    self.udp_meter.start()
                except RuntimeError:
                    self.udp_meter.sock.close()
                    if self.udp_meter.legacy_sock is not None:
                        self.udp_meter.legacy_sock.close()
                    self.udp_meter = None
                    raise
            #pass 
        else:
            print("Serial thread not started")
            #pass
        # Start the WSJTX thread in any case.
        #print(" WSJT-X thread started in comms function
        #self.wsjtx_decode = WSJTX_Decode()      # Start the WSJTx UDP Thread - runs always for now.
        #self.wsjtx_decode.start()      # start the WSJTX_Decode thread now 
        if (ROTOR_ENABLE == 1):
            self.start_UDP_rotor()      # start up Rotator controller thread.
    
    def start_UDP_rotor(self):
        if self.udp_rotor and self.udp_rotor.is_alive():
            return
        print(" main loop starting up UDP Rotor!")
        self.udp_rotor = UDP_Rotor()
        try:
            self.udp_rotor.start()
        except RuntimeError:
            self.udp_rotor.sock.close()
            self.udp_rotor = None
            raise

    def NewFile(self):
        print("New File!")

    def OpenFile(self):
        name = askopenfilename()
        print(name)

    def About(self):
        print(version_string)
        abt = create_subwindow(self.master, "About RF Power Meter & Band Decoder", width=700, height=400)
        screen_width = abt.winfo_screenwidth()
        screen_height = abt.winfo_screenheight()                
        w = 700   # width of our app window
        h = 200   # height of our app window
        x = screen_width/3
        y = screen_height/4
        print('Window size and placement is %dx%d+%d+%d' % (w, h, x, y))
        abt.title("Remote RF Wattmeter Desktop Companion")
        abt.geometry('%dx%d+%d+%d' % (w, h, x, y))
        self.abt_label = tk.Label(abt, text="{}\n\n More info @ {}\n\nIncludes portions of work from {} and\n{}" .format(version_string, my_git_site, nextion_git_site, pywsjtx_git_site),font=('Helvetica', 10, 'bold'), bg="grey94", fg="black")
        self.abt_label.place(x=60, y=0)

    def mainloop(self, *args):
        # Overriding mainloop so that we can do cleanup of our threads
        # *If* any arguments were provided, we would pass them on to Tk.frame
        super().mainloop(*args)
        global comms
        # When main loop finishes, shutdown Serial_RxTx and UDP and WSJTX threads if necessary
        if self.serial_rx:
            self.serial_rx.stop()
            print("Stopping Serial Thread")
        #if self.wsjtx_decode:
        #    self.wsjtx_decode.stop()
        #    print("Stopping WSJT-X Thread")
        if self.udp_meter:
            self.udp_meter.stop()
            print("Stopping UDP Meter Network Thread")
        if self.udp_rotor:
            self.udp_rotor.stop()
            self.udp_rotor.join(timeout=0.5)
            print("Stopping UDP Rotator Network Thread")

    def open_station_profiles(self):
        def apply_live(prof, path):
            global port_name, comms, ser
            was_udp_meter = self.udp_meter is not None and self.udp_meter.is_alive()
            was_serial = self.serial_rx is not None and self.serial_rx.is_alive()
            was_rotor = self.udp_rotor is not None and self.udp_rotor.is_alive()
            if was_udp_meter:
                self.udp_meter.stop()
                self.udp_meter.join()
                self.udp_meter = None
            if was_serial:
                self.serial_rx.stop()
                self.serial_rx.join()
                self.serial_rx = None
            if was_rotor:
                self.udp_rotor.stop()
                self.udp_rotor.join(timeout=0.5)
                self.udp_rotor = None

            discard_meter_command()
            for i in range(len(meter_data)):
                meter_data[i] = ""
                meter_data_fl[i] = 0
            apply_station_profile(prof, path)
            port_name = prof["port"]
            meter_protocol_monitor.reset(myRig_meter_ID)
            self.master.title(myTitle)
            if hasattr(self, "RIG_label"):
                self.RIG_label.config(text=myRig)
            if port_name == "UDP":
                comms = None
                ser = None
                self.comm()
            elif port_name:
                comms = False
                try:
                    ser = serial.Serial(port=port_name, baudrate=115200, timeout=1)
                    ser.close()
                except serial.SerialException as error:
                    ser = None
                    tkinter.messagebox.showerror("Serial communication", str(error), parent=self.master)
                    return
                self.comm()

        station_profiles.open_profile_manager(
            self.master, APP_DIR, ACTIVE_PROFILE_PATH, current_station_profile(),
            on_apply=apply_live,
        )

    def start_cfg(self):
        Cfg_Mtr(self.master)
        print(" ---->  Started Config Window")    
        
    def start_table_cfg(self):
        Table_Cfg_Mtr(self.master)
        print(" ---->  Started Table Config Window")

    def start_cfg_rtr(self):
        rotator_config_editor.open_editor(
            self.master, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO,
            lambda: rotor_data[0])
        print(" ---->  Started Rotator Config Window")   
#
#
#-------------------------------------- Rotator Configuration Window ---------------------------------------------
#
class Cfg_Rtr(tk.Frame):      
#    def __init__(self):
        # Call superclass constructor
#        super().__init__()   
    def __init__(self, master=None): 
        # Call superclass constructor
        super().__init__(master) 
        self.Cfg_Rtr_Window()

    def Cfg_Rtr_Window(self):   
        #global xxx
               
        print("Config Screen Goes Here")
        rtr_cfg = tk.Toplevel(getattr(self, "master", None))
        screen_width = rtr_cfg.winfo_screenwidth()
        screen_height = rtr_cfg.winfo_screenheight()                
        w = 1000   # width of our app window
        h = 940   # height of our app window
        x = screen_width/3
        y = screen_height/30
        print('Window size and placement is %dx%d+%d+%d' % (w, h, x, y))
        rtr_cfg.title("Remote Rotator Configuration Editor")
        configure_editor_position(rtr_cfg, ROTATOR_CONFIG_POSITION_FILE, w, h, x, y)
        self.rtr_cfg_win = rtr_cfg
        self.Rtr_Cfg_Band_label = tk.Label(rtr_cfg, text="Current AZ Rotor position is {}" .format(rotor_data[0]),font=('Helvetica', 18, 'bold'), bg="grey94", fg="black")
        self.Rtr_Cfg_Band_label.place(x=310, y=0)
        #time.sleep(0.1)
#
#
#---------------------------  Wattmeter and Band Decoder Configuration Table Editor Window----------------------------------------
#
class PowerCalibration:
    P_Units: tk.StringVar
    Pwr_Hi: tk.StringVar
    Pwr_Lo: tk.StringVar
    Cal_Hi_btn: tk.Button
    Cal_Lo_btn: tk.Button
    Cal_Fwd_btn: tk.Button
    Cal_Ref_btn: tk.Button
    Cal_HiV_F_Text: tk.Label
    Cal_HiV_R_Text: tk.Label
    Cal_LoV_F_Text: tk.Label
    Cal_LoV_R_Text: tk.Label
    Cfg_Band_label: tk.Label
    cal_band: Optional[str]
    cal_points: Dict[bool, Tuple[float, float, float]]

    def measure_power(self, high):
        units = self.P_Units.get()
        text = (self.Pwr_Hi if high else self.Pwr_Lo).get().strip()
        try:
            target = float(text)
        except ValueError:
            tkinter.messagebox.showerror("Calibration", "Enter a numeric power level.")
            return
        if not math.isfinite(target) or (units == "Watts" and target <= 0):
            tkinter.messagebox.showerror("Calibration", "Enter a finite level; Watts must be positive.")
            return
        if "save_cal_power_prefs" in globals():
            save_cal_power_prefs(units, self.Pwr_Hi.get(), self.Pwr_Lo.get())
        dbm = 10 * math.log10(target) + 30 if units == "Watts" else target
        command = str((78 if high else 76) + (units == "Watts"))
        band = meter_data[2]
        if not band:
            tkinter.messagebox.showerror("Calibration", "No current meter band is available.")
            return
        if self.cal_band != band:
            self.cal_points.clear()
            self.cal_band = band
        self.cal_points.pop(high, None)
        self._cal_command(command, str(target), band, (high, dbm))

    def calculate_power(self, forward):
        if self.cal_band != meter_data[2] or True not in self.cal_points or False not in self.cal_points:
            tkinter.messagebox.showerror("Calibration", "Measure both points on the current band first.")
            return
        high, low = self.cal_points[True], self.cal_points[False]
        if high[0] <= low[0] or abs(high[1 if forward else 2] - low[1 if forward else 2]) < 0.000001:
            tkinter.messagebox.showerror("Calibration", "High power must exceed low power, with distinct detector voltages.")
            return
        self._cal_command("75" if forward else "74", "", self.cal_band, None)

    def _cal_command(self, command, value, band, point):
        self.Cal_Hi_btn.config(state='disabled')
        self.Cal_Lo_btn.config(state='disabled')
        self.Cal_Fwd_btn.config(state='disabled')
        self.Cal_Ref_btn.config(state='disabled')
        sequence = cal_response[0]
        Send_Mtr_Cmds().send_meter_cmd(command, value, True)
        deadline = time.monotonic() + 3.0
        self._wait_for_cal(command, band, point, sequence, deadline)

    def _wait_for_cal(self, command, band, point, sequence, deadline):
        response = cal_response
        expected = "161" if point is not None else "160"
        if (response[0] > sequence and response[1] == expected and response[2] == band
                and response[3] in ("", "0", command)):
            if point is not None:
                high, dbm = point
                values = response[4]
                fwd, ref = (values[0], values[2]) if high else (values[1], values[3])
                self.cal_points[high] = (dbm, float(fwd), float(ref))
                (self.Cal_HiV_F_Text if high else self.Cal_LoV_F_Text).config(text="F:" + fwd + "VDC")
                (self.Cal_HiV_R_Text if high else self.Cal_LoV_R_Text).config(text="R:" + ref + "VDC")
            self._enable_cal_buttons()
        elif time.monotonic() >= deadline:
            self._enable_cal_buttons()
            tkinter.messagebox.showerror("Calibration", "Meter did not confirm calibration. Check the connection, band, and meter messages.")
        else:
            self.Cfg_Band_label.after(50, self._wait_for_cal, command, band, point, sequence, deadline)

    def _enable_cal_buttons(self):
        self.Cal_Hi_btn.config(state='normal')
        self.Cal_Lo_btn.config(state='normal')
        state = 'normal' if len(self.cal_points) == 2 and self.cal_band == meter_data[2] else 'disabled'
        self.Cal_Fwd_btn.config(state=state)
        self.Cal_Ref_btn.config(state=state)

    def Cal_Hi(self):
        self.measure_power(True)

    def Cal_Lo(self):
        self.measure_power(False)

    def Cal_Fwd(self):
        self.calculate_power(True)

    def Cal_Ref(self):
        self.calculate_power(False)


def cancel_factory_reset(owner=None):
    global meter_reset_owner, meter_command_owner, meter_reset_claim_sequence, send_meter_cmd_flag
    with meter_command_lock:
        if meter_reset_owner is None or (owner is not None and owner is not meter_reset_owner):
            return False
        if send_meter_cmd_flag and meter_command_owner is meter_reset_owner:
            send_meter_cmd_flag = False
            meter_command_owner = None
        meter_reset_owner = None
        meter_reset_claim_sequence = None
        return True


def finish_factory_reset(window, owner, error=None):
    if not cancel_factory_reset(owner):
        return
    if not window.Reset_btn.winfo_exists():
        print("Factory reset window closed; any transmitted command has an unknown outcome")
        return
    window.Reset_btn.configure(state="normal", font=('Helvetica', 12, 'bold'), bg="grey94")
    if error:
        tkinter.messagebox.showerror("Factory reset", error)


def poll_factory_reset(window, owner, stage, deadline, previous_response):
    if meter_reset_owner is not owner:
        return
    if not window.Reset_btn.winfo_exists():
        finish_factory_reset(window, owner)
        return
    if time.monotonic() >= deadline:
        message = ("The meter did not respond; the reset start timed out." if stage == "start" else
                   "The reset response timed out. Its outcome is unknown; check the meter before retrying.")
        finish_factory_reset(window, owner, message)
        return
    if stage == "start" and cmd_flag == 1:
        previous_response = cmd_progress_response[0]
        if not Send_Mtr_Cmds().send_meter_cmd("194", "", True, owner):
            finish_factory_reset(window, owner, "Could not queue the reset command; its outcome is unknown.")
            return
        stage = "end"
        deadline = time.monotonic() + 5.0
    elif stage == "end" and cmd_flag == 0:
        sequence, result = cmd_progress_response
        if meter_reset_claim_sequence is None or sequence <= max(previous_response, meter_reset_claim_sequence):
            window._root().after(100, poll_factory_reset, window, owner, stage, deadline, previous_response)
            return
        if result == "EEPROM_WRITE_BLOCKED":
            finish_factory_reset(window, owner,
                "An EEPROM write was blocked during reset. Its outcome is unknown; check the meter before retrying.")
        elif result:
            finish_factory_reset(window, owner,
                "The meter returned an unrecognized reset response; its outcome is unknown.")
        else:
            finish_factory_reset(window, owner)
        return
    window._root().after(100, poll_factory_reset, window, owner, stage, deadline, previous_response)


def factory_reset(window):
    global meter_reset_owner
    owner = object()
    with meter_command_lock:
        busy = (meter_reset_owner is not None or meter_command_inflight or
                send_meter_cmd_flag or cmd_flag or meter_protocol_monitor.is_capturing())
        if not busy:
            meter_reset_owner = owner
    if busy:
        tkinter.messagebox.showerror("Factory reset", "Another meter command is still in progress.")
        return
    window.Reset_btn.configure(state="disabled")
    print("Sending part 1 of 2 commands for Factory Reset")
    if not Send_Mtr_Cmds().send_meter_cmd("193", "", True, owner):
        finish_factory_reset(window, owner, "Could not queue the factory reset request.")
        return
    window._root().after(100, poll_factory_reset, window, owner, "start", time.monotonic() + 5.0, 0)


class Table_Cfg_Mtr(tk.Frame):
    global update_table_cfg_win_callback
#    def __init__(self):
        # Call superclass constructor
#        super().__init__()   
    def __init__(self, master=None): 
        # Call superclass constructor
        super().__init__(master) 
        self.Hi_Flag = 0
        self.Lo_Flag = 0
        self.Old_Band = 0
        self.Table_Cfg_Window()
        
    def NexProgram(self):
        m_cmd = Send_Mtr_Cmds()
        print("Switch Nextion to Program Connection")
        m_cmd.send_meter_cmd("96","", True)
        
    def NexOperate(self):
        m_cmd = Send_Mtr_Cmds()
        print("Switch Nextion to Operate Connection")
        m_cmd.send_meter_cmd("95","", True)

    def Cal_Dump(self):
        m_cmd = Send_Mtr_Cmds()
        print("Dump Cal Table")
        m_cmd.send_meter_cmd("252","", True)

    def Cal_Temp(self):
        m_cmd = Send_Mtr_Cmds()
        print("Cal Temperature")
        m_cmd.send_meter_cmd("84",self.Temp.get(), True)

    def Cal_HVDC(self):
        m_cmd = Send_Mtr_Cmds()
        print("Cal HV DC")
        m_cmd.send_meter_cmd("88",self.HVDC.get(), True)

    def Cal_V14(self):
        m_cmd = Send_Mtr_Cmds()
        print("Cal 14VDC")
        m_cmd.send_meter_cmd("87",self.V14.get(), True)
  
    def Cal_Curr(self):
        m_cmd = Send_Mtr_Cmds()
        print("Cal Current")
        m_cmd.send_meter_cmd("86",self.Curr.get(), True)
    
    def Cal_Curr0(self):
        m_cmd = Send_Mtr_Cmds()
        print("Cal No Load Current")
        m_cmd.send_meter_cmd("85",self.Curr0.get(), True)

    def Set_B_Dec_In_Mode(self):
        mode = self.BDec_In.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomInp.get(), "Input Port")
                self.CustomInp.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != Inp_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Input Port".format(mode))
            send_meter_cmd_reliable("65", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Input Port using {}".format(pattern))
            send_meter_cmd_reliable("69", pattern)
        self.Update_table_cfg_Decoder()

    def Set_B_Dec_A_Mode(self):
        mode = self.BDec_A.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomA.get(), "Port A")
                self.CustomA.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortA_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port A".format(mode))
            send_meter_cmd_reliable("64", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port A using {}".format(pattern))
            send_meter_cmd_reliable("68", pattern)
        self.Update_table_cfg_Decoder()

    def Set_B_Dec_B_Mode(self):
        mode = self.BDec_B.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomB.get(), "Port B")
                self.CustomB.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortB_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port B".format(mode))
            send_meter_cmd_reliable("63", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port B using {}".format(pattern))
            send_meter_cmd_reliable("67", pattern)
        self.Update_table_cfg_Decoder()

    def Set_B_Dec_C_Mode(self):
        mode = self.BDec_C.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomC.get(), "Port C")
                self.CustomC.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortC_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port C".format(mode))
            send_meter_cmd_reliable("62", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port C using {}".format(pattern))
            send_meter_cmd_reliable("66", pattern)
        self.Update_table_cfg_Decoder()

    def Dis_OTRSP_Band_Change(self):   # Commit to EEPROM
        val = "1" if self.Dis_OTRPS_Ch.get() == 1 else "0"
        print(("DISABLE" if val == "1" else "ENABLE") + " Band Change by OTRSP AUX1 Command")
        send_meter_cmd_reliable("61", val)
        self.Update_table_cfg_Decoder()

    def PTT_Input_Polarity(self):   # Commit to EEPROM
        val = "1" if self.PTT_IN_pol.get() == 1 else "0"
        print("Set PTT Input to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("59", val)
        self.Update_table_cfg_Decoder()
    
    def PTT_Ouput_Polarity(self):   # Commit to EEPROM
        val = "1" if self.PTT_OUT_pol.get() == 1 else "0"
        print("Set PTT Output to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("58", val)
        self.Update_table_cfg_Decoder()
    
    def CW_Key_Polarity(self):   # Commit to EEPROM
        val = "1" if self.CW_KEY_OUT_pol.get() == 1 else "0"
        print("Set CW Key Out to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("57", val)
        self.Update_table_cfg_Decoder()

    def PortA_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("56", str(self.PORTA_IS_PTT_var.get()))
        self.Update_table_cfg_Decoder()

    def PortB_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("55", str(self.PORTB_IS_PTT_var.get()))
        self.Update_table_cfg_Decoder()

    def PortC_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("54", str(self.PORTC_IS_PTT_var.get()))
        self.Update_table_cfg_Decoder()
    
    def GetDecoderValues(self):   # Query msg 172 and wait for fresh reply
        print("Retrieve Band Decoder Translation Modes and current band custom patterns")
        return request_decoder_values()

    def Save_to_Meter(self):   # Commit to EEPROM
        m_cmd = Send_Mtr_Cmds()
        print("Save cal table changes to Meter's EEPROM")
        m_cmd.send_meter_cmd("195","", True)    

    def Toggle_Ser_Data(self):
        m_cmd = Send_Mtr_Cmds()
        print("Toggle Meter Serial Data Output Stream")
        m_cmd.send_meter_cmd("209","2", True)

    def Show_MeterID(self):
        print("Meter ID received is ", meter_data[0])

    # this page will collect Auto Cal hi and lo power levels issueing commands for each
    # the power levels can be slider, or best is to type it in and remember the last value
    #   in a cfg file entry for future use
    # also read in a cfg file and save one back out.
    #start with issueing auto cal commands. Add factory reset button.

    def Table_Cfg_Window(self):   
        global Dis_OTRPS_Ch_flag
        global Inp_Val
        global PortA_Val
        global PortB_Val
        global PortC_Val
        global InputPort_pattern
        global PortA_pattern
        global PortB_pattern
        global PortC_pattern
        global PTT_IN_POLARITY_Val
        global PTT_OUT_POLARITY_Val
        global CW_KEY_OUT_POLARITY_val
        global PORTA_IS_PTT_Val
        global PORTB_IS_PTT_Val
        global PORTC_IS_PTT_Val                
        print("Table Config Screen Goes Here")
        table_cfg = tk.Toplevel(getattr(self, "master", None))
        screen_width = table_cfg.winfo_screenwidth()
        screen_height = table_cfg.winfo_screenheight()                
        w = 1000   # width of our app window
        h = 940   # height of our app window
        x = screen_width/3
        y = screen_height/30
        print('Window size and placement is %dx%d+%d+%d' % (w, h, x, y))
        table_cfg.title("Remote Wattmeter Configuration Table Editor")
        configure_editor_position(table_cfg, METER_TABLE_POSITION_FILE, w, h, x, y)
        self.table_cfg_win = table_cfg
        
        self.Table_Cfg_Band_label = tk.Label(table_cfg, text="Current Band for Edit is {}" .format(meter_data[2]),font=('Helvetica', 18, 'bold'), bg="grey94", fg="black")
        self.Table_Cfg_Band_label.place(x=330, y=10) 
        
        self.Choose_Band = tk.Label(table_cfg, text="Choose a Band to Configure from the list",font=('Helvetica', 12, 'bold'), justify='right')
        self.Choose_Band.place(x=70, y=190, height=20, width=350)
        
        # Create the listbox
        listbox = Listbox(table_cfg, height=10, width=20, font="arial 12 bold")
        listbox.place(x=420, y=190, height=200, width=60)
        
        #listbox           
        def on_item_click(event):
            m_cmd = Send_Mtr_Cmds()
            band_selected = listbox.get(listbox.curselection())
            print("Band Selected: " + str(band_selected))
            #label = tk.Label(table_cfg, text=f"Selected item : {selected_item}", font="arial 12 bold")
            #label.pack()
 
            if band_selected == "HF":
                #self.band_HF
                m_cmd.send_meter_cmd("230","", True)
            elif band_selected == "160M":
                #self.band_160 
                m_cmd.send_meter_cmd("231","", True)
            elif band_selected == "80M":
                #self.band_80 
                m_cmd.send_meter_cmd("232","", True)
            elif band_selected == "60M":
                #self.band_60 
                m_cmd.send_meter_cmd("233","", True)
            elif band_selected == "40M":
                #self.band_40 
                m_cmd.send_meter_cmd("234","", True)
            elif band_selected == "30M":
                #self.band_30 
                m_cmd.send_meter_cmd("235","", True)
            elif band_selected == "20M":
                #self.band_20 
                m_cmd.send_meter_cmd("236","", True)
            elif band_selected == "17M":
                #self.band_17 
                m_cmd.send_meter_cmd("237","", True)
            elif band_selected == "15M":
                #self.band_15 
                m_cmd.send_meter_cmd("238","", True)
            elif band_selected == "12M":
                #self.band_12 
                m_cmd.send_meter_cmd("239","", True)
            elif band_selected == "10M":
                #self.band_10 
                m_cmd.send_meter_cmd("240","", True)
            elif band_selected == "6M":
                #self.band_50 
                m_cmd.send_meter_cmd("241","", True)
            elif band_selected == "2M":
                #self.band_144 
                m_cmd.send_meter_cmd("242","", True)
            elif band_selected == "1.25M":
                #self.band_222
                m_cmd.send_meter_cmd("243","", True)
            elif band_selected == "70cm":
                #self.band_432
                m_cmd.send_meter_cmd("244","", True)            
            elif band_selected == "33cm":
                #self.band_902 
                m_cmd.send_meter_cmd("245","", True)
            elif band_selected == "23cm":
                #self.band_1296 
                m_cmd.send_meter_cmd("246","", True)
            elif band_selected == "13cm":
                #self.band_2304
                m_cmd.send_meter_cmd("247","", True)
            elif band_selected == "9cm":
                #self.band_3300
                m_cmd.send_meter_cmd("248","", True)
            elif band_selected == "6cm":
                #self.band_5760 
                m_cmd.send_meter_cmd("249","", True)
            elif band_selected == "3cm":
                #self.band_144 
                m_cmd.send_meter_cmd("250","", True)
            else: 
                #self.band_HF
                m_cmd.send_meter_cmd("230","", True)
        
        # Add items to the listbox
        listbox.insert(END, "HF")
        listbox.insert(END, "160M")
        listbox.insert(END, "80M")
        listbox.insert(END, "60M")
        listbox.insert(END, "40M")
        listbox.insert(END, "30M")
        listbox.insert(END, "20M")
        listbox.insert(END, "17M")
        listbox.insert(END, "15M")
        listbox.insert(END, "12M")
        listbox.insert(END, "10M")
        listbox.insert(END, "6M")
        listbox.insert(END, "2M")
        listbox.insert(END, "1.25M")
        listbox.insert(END, "70cm")
        listbox.insert(END, "33cm")
        listbox.insert(END, "23cm")
        listbox.insert(END, "13cm")
        listbox.insert(END, "9cm")
        listbox.insert(END, "6cm")
        listbox.insert(END, "3cm")
        
        # Bind the event to the listbox
        listbox.bind("<<ListboxSelect>>", on_item_click)
         
        self.NexOperate_btn = tk.Button(table_cfg, text='Nextion\nOperate', command = self.NexOperate,font=('Helvetica', 12, 'bold'))
        self.NexOperate_btn.place(x=90, y=50, height=60, width=100) 
        self.NexProgram_btn = tk.Button(table_cfg, text='Nextion\nProgram', command = self.NexProgram,font=('Helvetica', 12, 'bold'))
        self.NexProgram_btn.place(x=210, y=50, height=60, width=100)  
        self.Toggle_Ser_Data_btn = tk.Button(table_cfg, text='Toggle\nData', command = self.Toggle_Ser_Data, font=('Helvetica', 12, 'bold'))
        self.Toggle_Ser_Data_btn.place(x=330, y=50, height=60, width=100) 
        self.Cal_Dump_btn = tk.Button(table_cfg, text='Dump Cal\nTable', command = self.Cal_Dump, font=('Helvetica', 12, 'bold'))
        self.Cal_Dump_btn.place(x=450, y=50, height=60, width=100) 
        self.Show_MeterID_btn = tk.Button(table_cfg, text='Show \nMeter ID', command = self.Show_MeterID,font=('Helvetica', 12, 'bold'))
        self.Show_MeterID_btn.place(x=570, y=50, height=60, width=100)
        self.Reset_btn = tk.Button(table_cfg, text='Factory\nReset', command = self.Factory_Reset,font=('Helvetica', 12, 'bold'))
        self.Reset_btn.place(x=690, y=50, height=60, width=100)
        # Save any and all changes to EEPROM
        self.Save_to_Meter_btn = tk.Button(table_cfg, text='Save to\nMeter', command = self.Save_to_Meter, font=('Helvetica', 12, 'bold'), state='normal')
        self.Save_to_Meter_btn.place(x=810, y=50, height=60, width=100)
        
        #
        #  Cal Temp, Voltage and Current
        #
        self.Temp = StringVar(table_cfg)
        self.Temp.set("0")  # default entry
        self.HVDC = StringVar(table_cfg)
        self.HVDC.set("28.0")  # default entry
        self.V14 = StringVar(table_cfg)
        self.V14.set("13.6")  # default entry
        self.Curr = StringVar(table_cfg)
        self.Curr.set("10.0")  # default entry
        self.Curr0 = StringVar(table_cfg)
        self.Curr0.set("0.0")  # default entry

        self.Cal_VText = tk.Label(table_cfg,text='--------Calibrate Temp Volts and Current--------', font=('Helvetica', 12, 'bold'), justify=LEFT)
        self.Cal_VText.place(x=560, y=140, height=20)
        self.Cal1_VText = tk.Label(table_cfg,text='1. Enter your measured values\n2. For Temp a value of 0 = no scaling applied\n3. For No Load Current turn off power\n4. Push Measure to calculate', font=('Helvetica', 10), justify=LEFT)
        self.Cal1_VText.place(x=560, y=160, height=60)

        self.Cal_Temp_Text = tk.Label(table_cfg,text='Enter Temp :', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Temp_Text.place(x=580, y=235, height=20, width=130) 
        self.Cal_Temp_Entry = tk.Entry(table_cfg, textvariable=self.Temp, font=('Helvetica', 12, 'bold'))
        self.Cal_Temp_Entry.place(x=700, y=235, height=20, width=60)     
        self.Cal_Temp_Entry.bind('<Return>', self.get_Temp)                        
        self.Cal_Temp_btn = tk.Button(table_cfg, text='Measure', command=self.Cal_Temp, font=('Helvetica', 12, 'bold'))
        self.Cal_Temp_btn.place(x=780, y=225, height=40, width=100)         

        self.Cal_HVDC_Text = tk.Label(table_cfg,text='Enter HV DC:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_HVDC_Text.place(x=580, y=275, height=20, width=130)
        self.Cal_HVDC_Entry = tk.Entry(table_cfg, textvariable=self.HVDC, font=('Helvetica', 12, 'bold'))
        self.Cal_HVDC_Entry.place(x=700, y=275, height=20, width=60)         
        self.Cal_HVDC_Entry.bind('<Return>', self.get_HVDC)                
        self.Cal_HVDC_btn = tk.Button(table_cfg, text='Measure', command=self.Cal_HVDC, font=('Helvetica', 12, 'bold'))
        self.Cal_HVDC_btn.place(x=780, y=265, height=40, width=100)

        self.Cal_V14_Text = tk.Label(table_cfg,text='Enter 14VDC:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_V14_Text.place(x=580, y=315, height=20, width=130)
        self.Cal_V14_Entry = tk.Entry(table_cfg, textvariable=self.V14, font=('Helvetica', 12, 'bold'))
        self.Cal_V14_Entry.place(x=700, y=315, height=20, width=60)         
        self.Cal_V14_Entry.bind('<Return>', self.get_V14)                
        self.Cal_V14_btn = tk.Button(table_cfg, text='Measure', command=self.Cal_V14, font=('Helvetica', 12, 'bold'))
        self.Cal_V14_btn.place(x=780, y=305, height=40, width=100)

        self.Cal_Curr_Text = tk.Label(table_cfg,text='Load Current:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Curr_Text.place(x=578, y=355, height=20, width=130)
        self.Cal_Curr_Entry = tk.Entry(table_cfg, textvariable=self.Curr, font=('Helvetica', 12, 'bold'))
        self.Cal_Curr_Entry.place(x=700, y=355, height=20, width=60)         
        self.Cal_Curr_Entry.bind('<Return>', self.get_Curr)                
        self.Cal_Curr_btn = tk.Button(table_cfg, text='Measure', command=self.Cal_Curr, font=('Helvetica', 12, 'bold'))
        self.Cal_Curr_btn.place(x=780, y=345, height=40, width=100)
        
        self.Cal_Curr0_Text = tk.Label(table_cfg,text='No Load Current:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Curr0_Text.place(x=560, y=395, height=20, width=130)
        self.Cal_Curr0_Entry = tk.Entry(table_cfg, textvariable=self.Curr0, font=('Helvetica', 12, 'bold'))
        self.Cal_Curr0_Entry.place(x=700, y=395, height=20, width=60)         
        self.Cal_Curr0_Entry.bind('<Return>', self.get_Curr0)                
        self.Cal_Curr0_btn = tk.Button(table_cfg, text='Measure', command=self.Cal_Curr0, font=('Helvetica', 12, 'bold'))
        self.Cal_Curr0_btn.place(x=780, y=385, height=40, width=100)

        self.CalV_Text = tk.Label(table_cfg,text='After measuring push the Save to Meter button\n to commit changes to EEPROM', font=('Helvetica', 10))  #, 'bold'))
        self.CalV_Text.place(x=600, y=425, height=60)

        #  Band Decoder Configuration
        self.CustomInp = StringVar(table_cfg)
        # Preset this value by reading results of Message 60 query when this window opened        
        self.CustomA = StringVar(table_cfg)        
        self.CustomB = StringVar(table_cfg)        
        self.CustomC = StringVar(table_cfg)
        self.BDec_In = IntVar(table_cfg)
        self.BDec_A = IntVar(table_cfg)
        self.BDec_B = IntVar(table_cfg)
        self.BDec_C = IntVar(table_cfg)
        self.Dis_OTRPS_Ch = IntVar(table_cfg)
        self.PTT_IN_pol = IntVar(table_cfg)
        self.PTT_OUT_pol = IntVar(table_cfg)
        self.CW_KEY_OUT_pol = IntVar(table_cfg)
        self.PORTA_IS_PTT_var = IntVar(table_cfg)
        self.PORTB_IS_PTT_var = IntVar(table_cfg)
        self.PORTC_IS_PTT_var = IntVar(table_cfg)

        self.Update_table_cfg_Decoder()
        self.CustomInp.set(format_custom_pattern(InputPort_pattern))  # default entry
        self.CustomA.set(format_custom_pattern(PortA_pattern))  # default entry
        self.CustomB.set(format_custom_pattern(PortB_pattern))  # default entry
        self.CustomC.set(format_custom_pattern(PortC_pattern))  # default entry
        self.BDec_In.set(Inp_Val)
        self.BDec_A.set(PortA_Val)
        self.BDec_B.set(PortB_Val)
        self.BDec_C.set(PortC_Val)
        self.Dis_OTRPS_Ch.set(Dis_OTRPS_Ch_flag)
        self.PTT_IN_pol.set(PTT_IN_POLARITY_Val)
        self.PTT_OUT_pol.set(PTT_OUT_POLARITY_Val)
        self.CW_KEY_OUT_pol.set(CW_KEY_OUT_POLARITY_val)
        self.PORTA_IS_PTT_var.set(PORTA_IS_PTT_Val)
        self.PORTB_IS_PTT_var.set(PORTB_IS_PTT_Val)
        self.PORTC_IS_PTT_var.set(PORTC_IS_PTT_Val)

        self.B_Decode_Text = tk.Label(table_cfg,text='------------Band Decoder Configuration------------', font=('Helvetica', 12, 'bold'))
        self.B_Decode_Text.place(x=340, y=490, height=60)

        self.B_Decode1_Text = tk.Label(table_cfg,text="Choose the Translation Mode for this band. For 'Custom', enter a hexadecimal pattern (0x00-0xFF). Press Apply.", font=('Helvetica', 10))
        self.B_Decode1_Text.place(x=80, y=530, height=60)

        self.B_Dec_In_Text = tk.Label(table_cfg,text='Input Port Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_In_Text.place(x=25, y=570, height=40, width=210)                        
        self.B_Dec_In_Radio = tk.Radiobutton(table_cfg, text="Transparent", variable=self.BDec_In, value=0, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=220, y=570, height=40)
        self.B_Dec_In_Radio = tk.Radiobutton(table_cfg, text="1-of-8", variable=self.BDec_In, value=1, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=335, y=570, height=40)
        self.B_Dec_In_Radio = tk.Radiobutton(table_cfg, text="Custom", variable=self.BDec_In, value=2, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=670, y=570, height=40)
        self.B_Dec_In_Entry = tk.Entry(table_cfg, textvariable=self.CustomInp, font=('Helvetica', 10))
        self.B_Dec_In_Entry.place(x=750, y=580, height=20, width=60)         
        self.B_Dec_In_Entry.bind('<Return>', self.get_CustomInp)                
        self.B_Dec_In_btn = tk.Button(table_cfg, text='Apply', command=self.Set_B_Dec_In_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_In_btn.place(x=840, y=575, height=30, width=100)

        self.B_Decode2_Text = tk.Label(table_cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode2_Text.place(x=80, y=603, height=13)

        self.B_Dec_A_Text = tk.Label(table_cfg,text='Port A Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_A_Text.place(x=25, y=620, height=40, width=210)      
        self.B_Dec_A_Radio = tk.Radiobutton(table_cfg, text="Transparent", variable=self.BDec_A, value=0, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=220, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(table_cfg, text="1-of-8", variable=self.BDec_A, value=1, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=335, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(table_cfg, text="OTRSP Lookup", variable=self.BDec_A, value=3, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=410, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(table_cfg, text="OTRSP Direct", variable=self.BDec_A, value=4, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=540, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(table_cfg, text="Custom", variable=self.BDec_A, value=2, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=670, y=620, height=40)
        self.B_Dec_A_Entry = tk.Entry(table_cfg, textvariable=self.CustomA, font=('Helvetica', 10))
        self.B_Dec_A_Entry.place(x=750, y=630, height=20, width=60)         
        self.B_Dec_A_Entry.bind('<Return>', self.get_CustomA)                
        self.B_Dec_A_btn = tk.Button(table_cfg, text='Apply', command=self.Set_B_Dec_A_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_A_btn.place(x=840, y=625, height=30, width=100)

        self.B_Decode3_Text = tk.Label(table_cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode3_Text.place(x=80, y=653, height=13)

        self.B_Dec_B_Text = tk.Label(table_cfg,text='Port B Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_B_Text.place(x=25, y=670, height=40, width=210)

        self.B_Dec_B_Radio = tk.Radiobutton(table_cfg, text="Transparent", variable=self.BDec_B, value=0, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=220, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(table_cfg, text="1-of-8", variable=self.BDec_B, value=1, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=335, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(table_cfg, text="OTRSP Lookup", variable=self.BDec_B, value=3, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=410, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(table_cfg, text="OTRSP Direct", variable=self.BDec_B, value=4, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=540, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(table_cfg, text="Custom", variable=self.BDec_B, value=2, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=670, y=670, height=40)
        self.B_Dec_B_Entry = tk.Entry(table_cfg, textvariable=self.CustomB, font=('Helvetica', 10))
        self.B_Dec_B_Entry.place(x=750, y=680, height=20, width=60)         
        self.B_Dec_B_Entry.bind('<Return>', self.get_CustomB)                
        self.B_Dec_B_btn = tk.Button(table_cfg, text='Apply', command=self.Set_B_Dec_B_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_B_btn.place(x=840, y=675, height=30, width=100)

        self.B_Decode4_Text = tk.Label(table_cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode4_Text.place(x=80, y=703, height=13)

        self.B_Dec_C_Text = tk.Label(table_cfg,text='Port C Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_C_Text.place(x=25, y=720, height=40, width=210)
        self.B_Dec_C_Radio = tk.Radiobutton(table_cfg, text="Transparent", variable=self.BDec_C, value=0, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=220, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(table_cfg, text="1-of-8", variable=self.BDec_C, value=1, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=335, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(table_cfg, text="OTRSP Lookup", variable=self.BDec_C, value=3, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=410, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(table_cfg, text="OTRSP Direct", variable=self.BDec_C, value=4, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=540, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(table_cfg, text="Custom", variable=self.BDec_C, value=2, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=670, y=720, height=40)
        self.B_Dec_C_Entry = tk.Entry(table_cfg, textvariable=self.CustomC, font=('Helvetica', 10))
        self.B_Dec_C_Entry.place(x=750, y=730, height=20, width=60)         
        self.B_Dec_C_Entry.bind('<Return>', self.get_CustomC)                
        self.B_Dec_C_btn = tk.Button(table_cfg, text='Apply', command=self.Set_B_Dec_C_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_C_btn.place(x=840, y=725, height=30, width=100)
        self.B_Dec_Disable = tk.Checkbutton(table_cfg, text='Disable Band Change on OTRSP Commands', variable=self.Dis_OTRPS_Ch, onvalue=1, command=self.Dis_OTRSP_Band_Change, font=('Helvetica', 10))
        self.B_Dec_Disable.place(x=80, y=760, height=40)

        self.B_Decode4_Text = tk.Label(table_cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode4_Text.place(x=80, y=790, height=13)

        self.B_Dec_PTT_OPTS = tk.Label(table_cfg,text='PTT Options ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_PTT_OPTS.place(x=25, y=810, height=20, width=210)
        self.B_Dec_PTT_IN_Pol = tk.Checkbutton(table_cfg, text='PTT Input Active High ', variable=self.PTT_IN_pol, onvalue=1, command=self.PTT_Input_Polarity, font=('Helvetica', 10))
        self.B_Dec_PTT_IN_Pol.place(x=220, y=810, height=20)
        self.B_Dec_PTT_OUT_Pol = tk.Checkbutton(table_cfg, text='PTT Output Active High', variable=self.PTT_OUT_pol, onvalue=1, command=self.PTT_Ouput_Polarity, font=('Helvetica', 10))
        self.B_Dec_PTT_OUT_Pol.place(x=400, y=810, height=20)
        self.CW_KEY_Pol = tk.Checkbutton(table_cfg, text="CW Key Polarity High", variable=self.CW_KEY_OUT_pol, onvalue=1, command=self.CW_Key_Polarity,font=('Helvetica', 10))
        self.CW_KEY_Pol.place(x=580, y=810, height=20)

        self.PortA_is_PTT_HI = tk.Radiobutton(table_cfg, text="Port A Follows PTT (Active High) ----- ", variable=self.PORTA_IS_PTT_var, value=2, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_HI.place(x=220, y=840, height=20)
        self.PortA_is_PTT_LO = tk.Radiobutton(table_cfg, text="Port A Follows PTT (Active Low) -----", variable=self.PORTA_IS_PTT_var, value=1, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_LO.place(x=460, y=840, height=20)
        self.PortA_is_PTT_OFF = tk.Radiobutton(table_cfg, text="Port A Follows PTT OFF", variable=self.PORTA_IS_PTT_var, value=0, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_OFF.place(x=700, y=840, height=20)
        
        self.PortB_is_PTT_HI = tk.Radiobutton(table_cfg, text="Port B Follows PTT (Active High) ----- ", variable=self.PORTB_IS_PTT_var, value=2, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_HI.place(x=220, y=870, height=20)
        self.PortB_is_PTT_LO = tk.Radiobutton(table_cfg, text="Port B Follows PTT (Active Low) ----- ", variable=self.PORTB_IS_PTT_var, value=1, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_LO.place(x=460, y=870, height=20)
        self.PortB_is_PTT_OFF = tk.Radiobutton(table_cfg, text="Port B Follows PTT OFF", variable=self.PORTB_IS_PTT_var, value=0, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_OFF.place(x=700, y=870, height=20)

        self.PortC_is_PTT_HI = tk.Radiobutton(table_cfg, text="Port C Follows PTT (Active High) ----- ", variable=self.PORTC_IS_PTT_var, value=2, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_HI.place(x=220, y=900, height=20)
        self.PortC_is_PTT_LO = tk.Radiobutton(table_cfg, text="Port C Follows PTT (Active Low) ----- ", variable=self.PORTC_IS_PTT_var, value=1, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_LO.place(x=460, y=900, height=20)
        self.PortC_is_PTT_OFF = tk.Radiobutton(table_cfg, text="Port C Follows PTT OFF", variable=self.PORTC_IS_PTT_var, value=0, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_OFF.place(x=700, y=900, height=20)
        
        self.update_table_cfg_win()
        time.sleep(0.1)

    def update_table_cfg_win(self):
        win = getattr(self, "table_cfg_win", None)
        if win is None or getattr(win, "_closing", False) or not win.winfo_exists():
            return
        self.Table_Cfg_Band_label.config(text="Current Band for Edit is {}" .format(meter_data[2]),font=('Helvetica', 18, 'bold'), bg="grey94", fg="black")
        if meter_data[2] != self.Old_Band:
            self.Old_Band = meter_data[2]
            self.Update_table_cfg_Decoder()
        elif decoder_update_seq != getattr(self, "_last_decoder_seq", -1):
            apply_decoder_globals_to_editor(self)
        schedule_subwindow_after(win, 100, self.update_table_cfg_win)

    def Update_table_cfg_Decoder(self):
        if self.GetDecoderValues():
            apply_decoder_globals_to_editor(self)
        else:
            apply_decoder_globals_to_editor(self)
      
    def get_Temp(self, event):
        temp_val = self.Cal_Temp_Entry.get()
        if temp_val == "":
            temp_val = "1"
        self.Temp.set(temp_val)             
        print(self.Temp.get())

    def get_HVDC(self, event):
        temp_val = self.Cal_HVDC_Entry.get()
        if temp_val == "":
            temp_val = "1"
        self.HVDC.set(temp_val)             
        print(self.HVDC.get())

    def get_V14(self, event):
        temp_val = self.Cal_V14_Entry.get()
        if temp_val == "":
            temp_val = "1"
        self.V14.set(temp_val)             
        print(self.V14.get())

    def get_Curr(self, event):
        temp_val = self.Cal_Curr_Entry.get()
        if temp_val == "":
            temp_val = "1"
        self.Curr.set(temp_val)             
        print(self.Curr.get())
        
    def get_Curr0(self, event):
        temp_val = self.Cal_Curr0_Entry.get()
        if temp_val == "":
            temp_val = "1"
        self.Curr0.set(temp_val)             
        print(self.Curr0.get())

    def get_CustomInp(self, event):
        try:
            self.CustomInp.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_In_Entry.get(), "Input Port")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomInp.get())

    def get_CustomA(self, event):
        try:
            self.CustomA.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_A_Entry.get(), "Port A")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomA.get())

    def get_CustomB(self, event):
        try:
            self.CustomB.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_B_Entry.get(), "Port B")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomB.get())

    def get_CustomC(self, event):
        try:
            self.CustomC.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_C_Entry.get(), "Port C")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomC.get())

    def Factory_Reset(self):      
        factory_reset(self)

#
#
#---------------------------  Wattmeter and Band Decoder Configuration Window ----------------------------------------
#
class Cfg_Mtr(PowerCalibration, tk.Frame):
    global update_cfg_win_callback
#    def __init__(self):
        # Call superclass constructor
#        super().__init__()   
    def __init__(self, master=None): 
        # Call superclass constructor
        super().__init__(master) 
        self.Hi_Flag = 0
        self.Lo_Flag = 0
        self.Old_Band = 0
        self.cal_band = None
        self.cal_points = {}
        self.Cfg_Window()
        
    def NexProgram(self):
        m_cmd = Send_Mtr_Cmds()
        print("Switch Nextion to Program Connection")
        m_cmd.send_meter_cmd("96","", True)
        
    def NexOperate(self):
        m_cmd = Send_Mtr_Cmds()
        print("Switch Nextion to Operate Connection")
        m_cmd.send_meter_cmd("95","", True)

    def Cal_Dump(self):
        m_cmd = Send_Mtr_Cmds()
        print("Dump Cal Table")
        m_cmd.send_meter_cmd("252","", True)

    def Set_B_Dec_In_Mode(self):
        mode = self.BDec_In.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomInp.get(), "Input Port")
                self.CustomInp.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != Inp_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Input Port".format(mode))
            send_meter_cmd_reliable("65", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Input Port using {}".format(pattern))
            send_meter_cmd_reliable("69", pattern)
        self.Update_cfg_Decoder()

    def Set_B_Dec_A_Mode(self):
        mode = self.BDec_A.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomA.get(), "Port A")
                self.CustomA.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortA_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port A".format(mode))
            send_meter_cmd_reliable("64", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port A using {}".format(pattern))
            send_meter_cmd_reliable("68", pattern)
        self.Update_cfg_Decoder()

    def Set_B_Dec_B_Mode(self):
        mode = self.BDec_B.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomB.get(), "Port B")
                self.CustomB.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortB_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port B".format(mode))
            send_meter_cmd_reliable("63", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port B using {}".format(pattern))
            send_meter_cmd_reliable("67", pattern)
        self.Update_cfg_Decoder()

    def Set_B_Dec_C_Mode(self):
        mode = self.BDec_C.get()
        pattern = None
        if mode == 2:
            try:
                pattern = parse_custom_pattern(self.CustomC.get(), "Port C")
                self.CustomC.set(format_custom_pattern(pattern))
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
                return
        if mode != PortC_Val or mode != 2:
            print("Applying Translation Mode {} to Band Decode Output Port C".format(mode))
            send_meter_cmd_reliable("62", mode)
        if mode == 2 and pattern is not None:
            print("Applying Custom Pattern to Band Decode Output Port C using {}".format(pattern))
            send_meter_cmd_reliable("66", pattern)
        self.Update_cfg_Decoder()

    def Dis_OTRSP_Band_Change(self):   # Commit to EEPROM
        val = "1" if self.Dis_OTRPS_Ch.get() == 1 else "0"
        print(("DISABLE" if val == "1" else "ENABLE") + " Band Change by OTRSP AUX1 Command")
        send_meter_cmd_reliable("61", val)
        self.Update_cfg_Decoder()

    def PTT_Input_Polarity(self):   # Commit to EEPROM
        val = "1" if self.PTT_IN_pol.get() == 1 else "0"
        print("Set PTT Input to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("59", val)
        self.Update_cfg_Decoder()
    
    def PTT_Ouput_Polarity(self):   # Commit to EEPROM
        val = "1" if self.PTT_OUT_pol.get() == 1 else "0"
        print("Set PTT Output to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("58", val)
        self.Update_cfg_Decoder()
    
    def CW_Key_Polarity(self):   # Commit to EEPROM
        val = "1" if self.CW_KEY_OUT_pol.get() == 1 else "0"
        print("Set CW Key Out to Active {} mode".format("HI" if val == "1" else "LOW"))
        send_meter_cmd_reliable("57", val)
        self.Update_cfg_Decoder()

    def PortA_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("56", str(self.PORTA_IS_PTT_var.get()))
        self.Update_cfg_Decoder()

    def PortB_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("55", str(self.PORTB_IS_PTT_var.get()))
        self.Update_cfg_Decoder()

    def PortC_is_PTT(self):   # Commit to EEPROM
        send_meter_cmd_reliable("54", str(self.PORTC_IS_PTT_var.get()))
        self.Update_cfg_Decoder()
    
    def GetDecoderValues(self):   # Query msg 172 and wait for fresh reply
        print("Retrieve Band Decoder Translation Modes and current band custom patterns")
        return request_decoder_values()

    def Save_to_Meter(self):   # Commit to EEPROM
        m_cmd = Send_Mtr_Cmds()
        print("Save cal table changes to Meter's EEPROM")
        m_cmd.send_meter_cmd("195","", True)    

    def Toggle_Ser_Data(self):
        m_cmd = Send_Mtr_Cmds()
        print("Toggle Meter Serial Data Output Stream")
        m_cmd.send_meter_cmd("209","2", True)

    def Show_MeterID(self):
        print("Meter ID received is ", meter_data[0])

    def Change_MeterID(self):
        global myRig_meter_ID, myTitle
        live_id = meter_data[0] if len(meter_data) > 0 and str(meter_data[0]).isdigit() else ""
        current_id = live_id or str(myRig_meter_ID)
        try:
            initial = int(current_id)
        except ValueError:
            initial = 101
        if not 100 <= initial < 120:
            initial = 101
        new_id = tkinter.simpledialog.askinteger(
            "Set Meter ID",
            f"Current Meter ID: {current_id}\n\n"
            "Enter new Meter ID (100-119).\n"
            "In file-backed mode the meter will save and reboot.",
            initialvalue=initial,
            minvalue=100,
            maxvalue=119,
            parent=getattr(self, "cfg_win", None),
        )
        if new_id is None:
            return
        new_id_str = str(new_id)
        print("Setting Meter ID on meter to", new_id_str)
        if not send_meter_cmd_reliable("50", new_id_str, timeout=1.0) or not wait_meter_command_idle(0.1):
            tkinter.messagebox.showerror(
                "Set Meter ID",
                "Could not send the Meter ID command. Verify the meter connection and try again.",
                parent=getattr(self, "cfg_win", None),
            )
            return
        myRig_meter_ID = new_id_str
        meter_protocol_monitor.reset(myRig_meter_ID)
        for i in range(len(meter_data)):
            meter_data[i] = ""
            meter_data_fl[i] = 0
        myTitle = f"RF Power Meter & Band Decoder - {myRig} - {port_name or 'UDP'} - Meter ID={myRig_meter_ID}"
        if getattr(self, "master", None) is not None:
            try:
                self.master.title(myTitle)
            except tk.TclError:
                pass
        tkinter.messagebox.showinfo(
            "Set Meter ID",
            f"Sent command to change Meter ID to {myRig_meter_ID}.\n\n"
            "The desktop app is now listening for Meter ID "
            f"{myRig_meter_ID}. Update and save your Station Profile if you want to keep this ID.",
            parent=getattr(self, "cfg_win", None),
        )

    # this page will collect Auto Cal hi and lo power levels issueing commands for each
    # the power levels can be slider, or best is to type it in and remember the last value
    #   in a cfg file entry for future use
    # also read in a cfg file and save one back out.
    #start with issueing auto cal commands. Add factory reset button.

    def Cfg_Window(self):   
        global Dis_OTRPS_Ch_flag
        global Inp_Val
        global PortA_Val
        global PortB_Val
        global PortC_Val
        global InputPort_pattern
        global PortA_pattern
        global PortB_pattern
        global PortC_pattern
        global PTT_IN_POLARITY_Val
        global PTT_OUT_POLARITY_Val
        global CW_KEY_OUT_POLARITY_val
        global PORTA_IS_PTT_Val
        global PORTB_IS_PTT_Val
        global PORTC_IS_PTT_Val                
        print("Config Screen Goes Here")
        cfg = tk.Toplevel(getattr(self, "master", None))
        screen_width = cfg.winfo_screenwidth()
        screen_height = cfg.winfo_screenheight()                
        w = 1000   # width of our app window
        h = 940   # height of our app window
        x = screen_width/3
        y = screen_height/30
        print('Window size and placement is %dx%d+%d+%d' % (w, h, x, y))
        cfg.title("Remote Wattmeter Configuration Editor")
        configure_editor_position(cfg, METER_CONFIG_POSITION_FILE, w, h, x, y)
        self.cfg_win = cfg
        self.Cfg_Band_label = tk.Label(cfg, text="Current Band for Edit is {}" .format(meter_data[2]),font=('Helvetica', 18, 'bold'), bg="grey94", fg="black")
        self.Cfg_Band_label.place(x=310, y=0) 
        self.NexOperate_btn = tk.Button(cfg, text='Nextion\nOperate', command = self.NexOperate,font=('Helvetica', 12, 'bold'))
        self.NexOperate_btn.place(x=90, y=50, height=60, width=100) 
        self.NexProgram_btn = tk.Button(cfg, text='Nextion\nProgram', command = self.NexProgram,font=('Helvetica', 12, 'bold'))
        self.NexProgram_btn.place(x=210, y=50, height=60, width=100)  
        self.Toggle_Ser_Data_btn = tk.Button(cfg, text='Toggle\nData', command = self.Toggle_Ser_Data, font=('Helvetica', 12, 'bold'))
        self.Toggle_Ser_Data_btn.place(x=330, y=50, height=60, width=100) 
        self.Cal_Dump_btn = tk.Button(cfg, text='Dump Cal\nTable', command = self.Cal_Dump, font=('Helvetica', 12, 'bold'))
        self.Cal_Dump_btn.place(x=450, y=50, height=60, width=100) 
        self.Show_MeterID_btn = tk.Button(cfg, text='Set\nMeter ID', command = self.Change_MeterID,font=('Helvetica', 12, 'bold'))
        self.Show_MeterID_btn.place(x=570, y=50, height=60, width=100)
        self.Reset_btn = tk.Button(cfg, text='Factory\nReset', command = self.Factory_Reset,font=('Helvetica', 12, 'bold'))
        self.Reset_btn.place(x=690, y=50, height=60, width=100)
        # Save any and all changes to EEPROM
        self.Save_to_Meter_btn = tk.Button(cfg, text='Save to\nMeter', command = self.Save_to_Meter, font=('Helvetica', 12, 'bold'), state='normal')
        self.Save_to_Meter_btn.place(x=810, y=50, height=60, width=100)
    
        cal_prefs = load_cal_power_prefs()
        self.Pwr_Hi = StringVar(cfg)
        self.Pwr_Hi.set(cal_prefs["pwr_hi"])
        self.Pwr_Lo = StringVar(cfg)
        self.Pwr_Lo.set(cal_prefs["pwr_lo"])
        self.Measure_Units = StringVar(cfg)
        self.Measure_Units.set(cal_prefs["units"])

        self.Cal_Text = tk.Label(cfg,text='--------Calibrate Fwd and Ref Power Measurements--------', font=('Helvetica', 12, 'bold'), justify=LEFT)
        self.Cal_Text.place(x=40, y=140, height=20)
        self.Cal1_Text = tk.Label(cfg,text='1. Choose Units then enter high and low power levels for this band\n2. Transmit a steady carrier at each power level pushing Measure for each\n3. Push Cal Fwd Power or Cal Ref Power button to calculate', font=('Helvetica', 10), justify=LEFT)
        self.Cal1_Text.place(x=40, y=160, height=60)

        self.P_Units = StringVar(cfg, cal_prefs["units"])
        #self.var.set("dBm")
        self.Cal_Choose_Units_L = tk.Label(cfg, text="Choose Units: ",font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Choose_Units_L.place(x=100, y=225, height=20, width=130)
        self.Cal_Choose_Watts = tk.Radiobutton(cfg, text="Watts", variable=self.P_Units, value="Watts", command = self.Choice_Units, font=('Helvetica', 12, 'bold'))
        self.Cal_Choose_Watts.place(x=230, y=225, height=20)
        self.Cal_Choose_dBm = tk.Radiobutton(cfg, text="dBm", variable=self.P_Units, value="dBm", command = self.Choice_Units, font=('Helvetica', 12, 'bold'))
        self.Cal_Choose_dBm.place(x=320, y=225, height=20)

        self.Cal_Hi_Text = tk.Label(cfg,text='Enter Hi Pwr:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Hi_Text.place(x=30, y=270, height=20, width=130) 
        self.Cal_Hi_Entry = tk.Entry(cfg, textvariable=self.Pwr_Hi, font=('Helvetica', 12, 'bold'))
        self.Cal_Hi_Entry.place(x=150, y=270, height=20, width=58)
        self.Cal_Hi_Entry.bind('<Return>', self.get_Hi_Watts)
        self.Cal_Hi_Entry.bind('<FocusOut>', self.get_Hi_Watts)
        self.Cal_Hi_Unit_label = tk.Label(cfg, textvariable=self.P_Units, font=('Helvetica', 11, 'bold'), anchor='w')
        self.Cal_Hi_Unit_label.place(x=212, y=270, height=20, width=48)
        self.Cal_Hi_btn = tk.Button(cfg, text='Measure', command=self.Cal_Hi, font=('Helvetica', 12, 'bold'))
        self.Cal_Hi_btn.place(x=265, y=260, height=40, width=100)
        self.Cal_HiV_F_Text = tk.Label(cfg,text="F:0.00000VDC", font=('Helvetica', 12, 'bold'))
        self.Cal_HiV_F_Text.place(x=375, y=260, height=20, width=110)
        self.Cal_HiV_R_Text = tk.Label(cfg,text="R:0.00000VDC", font=('Helvetica', 12, 'bold'))
        self.Cal_HiV_R_Text.place(x=375, y=280, height=20, width=110)

        self.Cal_Lo_Text = tk.Label(cfg,text='Enter Lo Pwr:', font=('Helvetica', 12, 'bold'), justify='right')
        self.Cal_Lo_Text.place(x=30, y=320, height=20, width=130)
        self.Cal_Lo_Entry = tk.Entry(cfg, textvariable=self.Pwr_Lo, font=('Helvetica', 12, 'bold'))
        self.Cal_Lo_Entry.place(x=150, y=320, height=20, width=58)
        self.Cal_Lo_Entry.bind('<Return>', self.get_Lo_Watts)
        self.Cal_Lo_Entry.bind('<FocusOut>', self.get_Lo_Watts)
        self.Cal_Lo_Unit_label = tk.Label(cfg, textvariable=self.P_Units, font=('Helvetica', 11, 'bold'), anchor='w')
        self.Cal_Lo_Unit_label.place(x=212, y=320, height=20, width=48)
        self.Cal_Lo_btn = tk.Button(cfg, text='Measure', command=self.Cal_Lo, font=('Helvetica', 12, 'bold'))
        self.Cal_Lo_btn.place(x=265, y=310, height=40, width=100)
        self.Cal_LoV_F_Text = tk.Label(cfg,text="F:0.00000VDC", font=('Helvetica', 12, 'bold'))
        self.Cal_LoV_F_Text.place(x=375, y=310, height=20, width=110)
        self.Cal_LoV_R_Text = tk.Label(cfg,text="R:0.00000VDC", font=('Helvetica', 12, 'bold'))
        self.Cal_LoV_R_Text.place(x=375, y=330, height=20, width=110)

        self.Cal_Text = tk.Label(cfg,text='After measuring both high and low power for a given direction\n(Fwd or Ref) push the appropriate button to calibrate on this band\nCommit changes with Save to Meter button', font=('Helvetica', 10))  #, 'bold'))
        self.Cal_Text.place(x=40, y=360, height=60)

        self.Cal_Fwd_btn = tk.Button(cfg, text='Cal Fwd\nPower', command=self.Cal_Fwd, font=('Helvetica', 12, 'bold'), state='disabled')
        self.Cal_Fwd_btn.place(x=80, y=430, height=60, width=100) 
        self.Cal_Ref_btn = tk.Button(cfg,text='Cal Ref\nPower', command = self.Cal_Ref, font=('Helvetica', 12, 'bold'), state='disabled')
        self.Cal_Ref_btn.place(x=200, y=430, height=60, width=100)    
        
        #  Band Decoder Configuration
        self.CustomInp = StringVar(cfg)
        # Preset this value by reading results of Message 60 query when this window opened        
        self.CustomA = StringVar(cfg)        
        self.CustomB = StringVar(cfg)        
        self.CustomC = StringVar(cfg)
        self.BDec_In = IntVar(cfg)
        self.BDec_A = IntVar(cfg)
        self.BDec_B = IntVar(cfg)
        self.BDec_C = IntVar(cfg)
        self.Dis_OTRPS_Ch = IntVar(cfg)
        self.PTT_IN_pol = IntVar(cfg)
        self.PTT_OUT_pol = IntVar(cfg)
        self.CW_KEY_OUT_pol = IntVar(cfg)
        self.PORTA_IS_PTT_var = IntVar(cfg)
        self.PORTB_IS_PTT_var = IntVar(cfg)
        self.PORTC_IS_PTT_var = IntVar(cfg)

        self.Update_cfg_Decoder()
        self.CustomInp.set(format_custom_pattern(InputPort_pattern))  # default entry
        self.CustomA.set(format_custom_pattern(PortA_pattern))  # default entry
        self.CustomB.set(format_custom_pattern(PortB_pattern))  # default entry
        self.CustomC.set(format_custom_pattern(PortC_pattern))  # default entry
        self.BDec_In.set(Inp_Val)
        self.BDec_A.set(PortA_Val)
        self.BDec_B.set(PortB_Val)
        self.BDec_C.set(PortC_Val)
        self.Dis_OTRPS_Ch.set(Dis_OTRPS_Ch_flag)
        self.PTT_IN_pol.set(PTT_IN_POLARITY_Val)
        self.PTT_OUT_pol.set(PTT_OUT_POLARITY_Val)
        self.CW_KEY_OUT_pol.set(CW_KEY_OUT_POLARITY_val)
        self.PORTA_IS_PTT_var.set(PORTA_IS_PTT_Val)
        self.PORTB_IS_PTT_var.set(PORTB_IS_PTT_Val)
        self.PORTC_IS_PTT_var.set(PORTC_IS_PTT_Val)

        self.B_Decode_Text = tk.Label(cfg,text='------------Band Decoder Configuration------------', font=('Helvetica', 12, 'bold'))
        self.B_Decode_Text.place(x=340, y=490, height=60)

        self.B_Decode1_Text = tk.Label(cfg,text="Choose the Translation Mode for this band. For 'Custom', enter a hexadecimal pattern (0x00-0xFF). Press Apply.", font=('Helvetica', 10))
        self.B_Decode1_Text.place(x=80, y=530, height=60)

        self.B_Dec_In_Text = tk.Label(cfg,text='Input Port Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_In_Text.place(x=25, y=570, height=40, width=210)                        
        self.B_Dec_In_Radio = tk.Radiobutton(cfg, text="Transparent", variable=self.BDec_In, value=0, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=220, y=570, height=40)
        self.B_Dec_In_Radio = tk.Radiobutton(cfg, text="1-of-8", variable=self.BDec_In, value=1, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=335, y=570, height=40)
        self.B_Dec_In_Radio = tk.Radiobutton(cfg, text="Custom", variable=self.BDec_In, value=2, font=('Helvetica', 10))
        self.B_Dec_In_Radio.place(x=670, y=570, height=40)
        self.B_Dec_In_Entry = tk.Entry(cfg, textvariable=self.CustomInp, font=('Helvetica', 10))
        self.B_Dec_In_Entry.place(x=750, y=580, height=20, width=60)         
        self.B_Dec_In_Entry.bind('<Return>', self.get_CustomInp)                
        self.B_Dec_In_btn = tk.Button(cfg, text='Apply', command=self.Set_B_Dec_In_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_In_btn.place(x=840, y=575, height=30, width=100)

        self.B_Decode2_Text = tk.Label(cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode2_Text.place(x=80, y=603, height=13)

        self.B_Dec_A_Text = tk.Label(cfg,text='Port A Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_A_Text.place(x=25, y=620, height=40, width=210)      
        self.B_Dec_A_Radio = tk.Radiobutton(cfg, text="Transparent", variable=self.BDec_A, value=0, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=220, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(cfg, text="1-of-8", variable=self.BDec_A, value=1, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=335, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(cfg, text="OTRSP Lookup", variable=self.BDec_A, value=3, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=410, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(cfg, text="OTRSP Direct", variable=self.BDec_A, value=4, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=540, y=620, height=40)
        self.B_Dec_A_Radio = tk.Radiobutton(cfg, text="Custom", variable=self.BDec_A, value=2, font=('Helvetica', 10))
        self.B_Dec_A_Radio.place(x=670, y=620, height=40)
        self.B_Dec_A_Entry = tk.Entry(cfg, textvariable=self.CustomA, font=('Helvetica', 10))
        self.B_Dec_A_Entry.place(x=750, y=630, height=20, width=60)         
        self.B_Dec_A_Entry.bind('<Return>', self.get_CustomA)                
        self.B_Dec_A_btn = tk.Button(cfg, text='Apply', command=self.Set_B_Dec_A_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_A_btn.place(x=840, y=625, height=30, width=100)

        self.B_Decode3_Text = tk.Label(cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode3_Text.place(x=80, y=653, height=13)

        self.B_Dec_B_Text = tk.Label(cfg,text='Port B Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_B_Text.place(x=25, y=670, height=40, width=210)

        self.B_Dec_B_Radio = tk.Radiobutton(cfg, text="Transparent", variable=self.BDec_B, value=0, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=220, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(cfg, text="1-of-8", variable=self.BDec_B, value=1, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=335, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(cfg, text="OTRSP Lookup", variable=self.BDec_B, value=3, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=410, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(cfg, text="OTRSP Direct", variable=self.BDec_B, value=4, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=540, y=670, height=40)
        self.B_Dec_B_Radio = tk.Radiobutton(cfg, text="Custom", variable=self.BDec_B, value=2, font=('Helvetica', 10))
        self.B_Dec_B_Radio.place(x=670, y=670, height=40)
        self.B_Dec_B_Entry = tk.Entry(cfg, textvariable=self.CustomB, font=('Helvetica', 10))
        self.B_Dec_B_Entry.place(x=750, y=680, height=20, width=60)         
        self.B_Dec_B_Entry.bind('<Return>', self.get_CustomB)                
        self.B_Dec_B_btn = tk.Button(cfg, text='Apply', command=self.Set_B_Dec_B_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_B_btn.place(x=840, y=675, height=30, width=100)

        self.B_Decode4_Text = tk.Label(cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode4_Text.place(x=80, y=703, height=13)

        self.B_Dec_C_Text = tk.Label(cfg,text='Port C Mode ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_C_Text.place(x=25, y=720, height=40, width=210)
        self.B_Dec_C_Radio = tk.Radiobutton(cfg, text="Transparent", variable=self.BDec_C, value=0, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=220, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(cfg, text="1-of-8", variable=self.BDec_C, value=1, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=335, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(cfg, text="OTRSP Lookup", variable=self.BDec_C, value=3, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=410, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(cfg, text="OTRSP Direct", variable=self.BDec_C, value=4, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=540, y=720, height=40)
        self.B_Dec_C_Radio = tk.Radiobutton(cfg, text="Custom", variable=self.BDec_C, value=2, font=('Helvetica', 10))
        self.B_Dec_C_Radio.place(x=670, y=720, height=40)
        self.B_Dec_C_Entry = tk.Entry(cfg, textvariable=self.CustomC, font=('Helvetica', 10))
        self.B_Dec_C_Entry.place(x=750, y=730, height=20, width=60)         
        self.B_Dec_C_Entry.bind('<Return>', self.get_CustomC)                
        self.B_Dec_C_btn = tk.Button(cfg, text='Apply', command=self.Set_B_Dec_C_Mode, font=('Helvetica', 10, 'bold'))
        self.B_Dec_C_btn.place(x=840, y=725, height=30, width=100)
        self.B_Dec_Disable = tk.Checkbutton(cfg, text='Disable Band Change on OTRSP Commands', variable=self.Dis_OTRPS_Ch, onvalue=1, command=self.Dis_OTRSP_Band_Change, font=('Helvetica', 10))
        self.B_Dec_Disable.place(x=80, y=760, height=40)
        self.Features_Btn = tk.Button(
            cfg,
            text='Network, Web Login & OTRSP Features...',
            command=lambda: device_features.open_meter_features_dialog(
                cfg, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO),
            font=('Helvetica', 10, 'bold'),
        )
        self.Features_Btn.place(x=440, y=765, height=30, width=300)

        self.B_Decode4_Text = tk.Label(cfg,text='____________________________________________________________________________________________________________________________________________________')
        self.B_Decode4_Text.place(x=80, y=790, height=13)

        self.B_Dec_PTT_OPTS = tk.Label(cfg,text='PTT Options ', font=('Helvetica', 10, 'bold'), justify='right')
        self.B_Dec_PTT_OPTS.place(x=25, y=810, height=20, width=210)
        self.B_Dec_PTT_IN_Pol = tk.Checkbutton(cfg, text='PTT Input Active High ', variable=self.PTT_IN_pol, onvalue=1, command=self.PTT_Input_Polarity, font=('Helvetica', 10))
        self.B_Dec_PTT_IN_Pol.place(x=220, y=810, height=20)
        self.B_Dec_PTT_OUT_Pol = tk.Checkbutton(cfg, text='PTT Output Active High', variable=self.PTT_OUT_pol, onvalue=1, command=self.PTT_Ouput_Polarity, font=('Helvetica', 10))
        self.B_Dec_PTT_OUT_Pol.place(x=400, y=810, height=20)
        self.CW_KEY_Pol = tk.Checkbutton(cfg, text="CW Key Polarity High", variable=self.CW_KEY_OUT_pol, onvalue=1, command=self.CW_Key_Polarity,font=('Helvetica', 10))
        self.CW_KEY_Pol.place(x=580, y=810, height=20)

        self.PortA_is_PTT_HI = tk.Radiobutton(cfg, text="Port A Follows PTT (Active High) ----- ", variable=self.PORTA_IS_PTT_var, value=2, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_HI.place(x=220, y=840, height=20)
        self.PortA_is_PTT_LO = tk.Radiobutton(cfg, text="Port A Follows PTT (Active Low) -----", variable=self.PORTA_IS_PTT_var, value=1, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_LO.place(x=460, y=840, height=20)
        self.PortA_is_PTT_OFF = tk.Radiobutton(cfg, text="Port A Follows PTT OFF", variable=self.PORTA_IS_PTT_var, value=0, command=self.PortA_is_PTT, font=('Helvetica', 10))
        self.PortA_is_PTT_OFF.place(x=700, y=840, height=20)
        
        self.PortB_is_PTT_HI = tk.Radiobutton(cfg, text="Port B Follows PTT (Active High) ----- ", variable=self.PORTB_IS_PTT_var, value=2, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_HI.place(x=220, y=870, height=20)
        self.PortB_is_PTT_LO = tk.Radiobutton(cfg, text="Port B Follows PTT (Active Low) ----- ", variable=self.PORTB_IS_PTT_var, value=1, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_LO.place(x=460, y=870, height=20)
        self.PortB_is_PTT_OFF = tk.Radiobutton(cfg, text="Port B Follows PTT OFF", variable=self.PORTB_IS_PTT_var, value=0, command=self.PortB_is_PTT, font=('Helvetica', 10))
        self.PortB_is_PTT_OFF.place(x=700, y=870, height=20)

        self.PortC_is_PTT_HI = tk.Radiobutton(cfg, text="Port C Follows PTT (Active High) ----- ", variable=self.PORTC_IS_PTT_var, value=2, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_HI.place(x=220, y=900, height=20)
        self.PortC_is_PTT_LO = tk.Radiobutton(cfg, text="Port C Follows PTT (Active Low) ----- ", variable=self.PORTC_IS_PTT_var, value=1, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_LO.place(x=460, y=900, height=20)
        self.PortC_is_PTT_OFF = tk.Radiobutton(cfg, text="Port C Follows PTT OFF", variable=self.PORTC_IS_PTT_var, value=0, command=self.PortC_is_PTT, font=('Helvetica', 10))
        self.PortC_is_PTT_OFF.place(x=700, y=900, height=20)
        
        self.update_cfg_win()
        time.sleep(0.1)

    def update_cfg_win(self):
        win = getattr(self, "cfg_win", None)
        if win is None or getattr(win, "_closing", False) or not win.winfo_exists():
            return
        self.Cfg_Band_label.config(text="Current Band for Edit is {}" .format(meter_data[2]),font=('Helvetica', 18, 'bold'), bg="grey94", fg="black")
        if meter_data[2] != self.Old_Band:
            self.Old_Band = meter_data[2]
            self.Update_cfg_Decoder()
        elif decoder_update_seq != getattr(self, "_last_decoder_seq", -1):
            apply_decoder_globals_to_editor(self)
        schedule_subwindow_after(win, 100, self.update_cfg_win)

    def Update_cfg_Decoder(self):
        self.GetDecoderValues()
        apply_decoder_globals_to_editor(self)
      
    def Choice_Units(self):
        units = self.P_Units.get()
        self.Measure_Units.set(units)
        save_cal_power_prefs(units, self.Pwr_Hi.get(), self.Pwr_Lo.get())
        print("Calibration power units:", units)

    def get_Hi_Watts(self, event=None):
        temp_val = self.Cal_Hi_Entry.get().strip()
        if temp_val == "":
            temp_val = "1"
        self.Pwr_Hi.set(temp_val)
        save_cal_power_prefs(self.P_Units.get(), temp_val, self.Pwr_Lo.get())
        print("Hi Pwr:", self.Pwr_Hi.get(), self.P_Units.get())

    def get_Lo_Watts(self, event=None):
        temp_val = self.Cal_Lo_Entry.get().strip()
        if temp_val == "":
            temp_val = "1"
        self.Pwr_Lo.set(temp_val)
        save_cal_power_prefs(self.P_Units.get(), self.Pwr_Hi.get(), temp_val)
        print("Lo Pwr:", self.Pwr_Lo.get(), self.P_Units.get())

    def get_CustomInp(self, event):
        try:
            self.CustomInp.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_In_Entry.get(), "Input Port")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomInp.get())

    def get_CustomA(self, event):
        try:
            self.CustomA.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_A_Entry.get(), "Port A")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomA.get())

    def get_CustomB(self, event):
        try:
            self.CustomB.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_B_Entry.get(), "Port B")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomB.get())

    def get_CustomC(self, event):
        try:
            self.CustomC.set(format_custom_pattern(parse_custom_pattern(self.B_Dec_C_Entry.get(), "Port C")))
        except ValueError as error:
            tkinter.messagebox.showerror("Invalid Band Decoder Pattern", str(error))
            return
        print(self.CustomC.get())

    def Factory_Reset(self):      
        factory_reset(self)

def main(): 
    global hide_titlebar 

    root = tk.Tk()
    # Default to the upper-right corner if no saved position is visible.
    screen_width = root.winfo_screenwidth()
    screen_height = root.winfo_screenheight()
    print('Screen Width and Height is ', screen_width, screen_height)
    # calculate position x and y coordinates
    if (ROTOR_ENABLE != 1):
        w = 624   # width of our app window
        h = 44   # height of our app window
        x = screen_width - (w+10)
        y = 2
    else:   # add rotator buttons and AZ and Preset display fields
        w = 624   # width of our app window
        h = 66   # height of our app window
        x = screen_width - (w+10)
        y = 2
    position = read_window_position(root)
    if position is not None:
        x, y = position
    print('Window size and placement is %dx%d+%d+%d' % (w, h, x, y))
    root.geometry('%dx%d+%d+%d' % (w, h, x, y))
    root.update_idletasks()
    app = App(root) # frame within the Menu type window
    root.bind("<Configure>", lambda event: remember_window_position(root, event, app.last_window_position), add="+")
    menu = Menu(root)  # Menu type top level window
    root.config(menu=menu)
    root.title(myTitle)           # title can be edited in string constant at top of this file
    if callable(globals().get("enable_window_drag")):
        children = app.winfo_children() if hasattr(app, "winfo_children") else ()
        if not isinstance(children, (list, tuple)):
            children = ()
        drag_targets = [app] + [w for w in children if isinstance(w, tk.Label)]
        if (hide_titlebar) == TRUE:
            root.overrideredirect(True)
            for widget in drag_targets:
                enable_window_drag(root, widget, set_cursor=True)
        else:
            for widget in drag_targets:
                enable_window_drag(root, widget, set_cursor=False)
    elif (hide_titlebar) == TRUE:
        root.overrideredirect(True)
    filemenu = Menu(menu)
    menu.add_cascade(label="File", menu=filemenu)
    filemenu.add_command(label="New", command=(app.NewFile))
    filemenu.add_command(label="Open...", command=app.OpenFile)
    filemenu.add_command(label="Station Profiles...", command=app.open_station_profiles)
    filemenu.add_command(label="Open Additional Meter Panel...",
                         command=lambda: meter_panel.choose_and_open_meter_panel(root, APP_DIR))
    filemenu.add_separator()
    filemenu.add_command(label="Show Debug Log...", command=lambda: debug_log.show(root))
    filemenu.add_separator()
    filemenu.add_command(label="Exit", command=app.exit_protocol)
    configmenu = Menu(menu)
    menu.add_cascade(label="Configuration", menu=configmenu)
    configmenu.add_command(label="Edit Meter Config...", command=app.start_cfg)   
    configmenu.add_command(
        label="Meter Network, Web & Features...",
        command=lambda: device_features.open_meter_features_dialog(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    configmenu.add_command(label="Edit Meter Table...", command=app.start_table_cfg)   
    configmenu.add_command(label="Edit Rotor Config...", command=app.start_cfg_rtr)   
    configmenu.add_separator()

    meter_backup_menu = Menu(configmenu, tearoff=0)
    configmenu.add_cascade(label="Meter Backup & Restore", menu=meter_backup_menu)
    meter_backup_menu.add_command(
        label="Backup Meter Configuration...",
        command=lambda: meter_backup_gui.backup_meter_file(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    meter_backup_menu.add_command(
        label="Inspect / Compare Meter Backups...",
        command=lambda: meter_backup_gui.inspect_meter_file_backup(root))
    meter_backup_menu.add_command(
        label="Restore Meter Configuration...",
        command=lambda: meter_backup_gui.restore_meter_file(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    meter_backup_menu.add_command(
        label="Rollback Meter History (1-5)...",
        command=lambda: meter_backup_gui.rollback_meter_file(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    meter_backup_menu.add_separator()
    meter_backup_menu.add_command(
        label="Recover Meter Configuration...",
        command=lambda: meter_backup_gui.manual_recovery_meter(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))

    rotor_backup_menu = Menu(configmenu, tearoff=0)
    configmenu.add_cascade(label="Rotor Backup & Restore", menu=rotor_backup_menu)
    rotor_backup_menu.add_command(
        label="Backup Rotor Configuration...",
        command=lambda: rotator_backup_gui.backup_rotator(
            root, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
    rotor_backup_menu.add_command(
        label="Inspect / Compare Rotor Backups...",
        command=lambda: rotator_backup_gui.inspect_rotator_backup(root))
    rotor_backup_menu.add_command(
        label="Restore Rotor Configuration...",
        command=lambda: rotator_backup_gui.restore_file(
            root, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
    rotor_backup_menu.add_command(
        label="Rollback Rotor History (1-5)...",
        command=lambda: rotator_backup_gui.rollback_file(
            root, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))
    rotor_backup_menu.add_separator()
    rotor_backup_menu.add_command(
        label="Recover Rotor Configuration...",
        command=lambda: rotator_backup_gui.manual_recovery(
            root, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO))

    legacy_menu = Menu(configmenu, tearoff=0)
    configmenu.add_cascade(label="Legacy Upgrade & Migration (Pre-3.1)", menu=legacy_menu)
    legacy_menu.add_command(
        label="Capture Pre-3.0 Meter Settings (Partial)...",
        command=app.backup_legacy_meter)
    legacy_menu.add_command(
        label="Review Pre-3.0 Meter Settings (Offline)...",
        command=lambda: eeprom_backup_gui.review_legacy_meter(root))
    legacy_menu.add_command(
        label="Backup Legacy Meter EEPROM (v3.0)...",
        command=lambda: meter_backup_gui.backup_meter(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    legacy_menu.add_command(
        label="Inspect / Compare Legacy Meter EEPROM...",
        command=lambda: meter_backup_gui.inspect_meter_backup(root))
    legacy_menu.add_command(
        label="Migrate Meter EEPROM to v3.1 File...",
        command=lambda: meter_backup_gui.migrate_meter_file(
            root, IPADDR_OF_METER, PORTNUM_OF_METER_SENDTO))
    legacy_menu.add_separator()
    legacy_menu.add_command(
        label="Migrate Rotor EEPROM to v3.1 File...",
        command=lambda: rotator_backup_gui.prepare_file_migration(
            root, IPADDR_OF_ROTOR, PORTNUM_OF_ROTOR_SENDTO, migrate=True))
    helpmenu = Menu(app)
    menu.add_cascade(label="Help", menu=helpmenu)
    helpmenu.add_command(label="About...", command=app.About)   

    #if comms == False:          # Serial Thread startup if enabled
    app.comm()           # calling this here (with comms=false) will toggle serial comms to start up and run and comms will be = True

    mp = globals().get("meter_panel")
    if callable(getattr(mp, "reopen_saved_panels", None)):
        root.after(200, lambda: mp.reopen_saved_panels(root, APP_DIR))

    #if comms == None:           # USP thread for ethernet option to serial.  UDP_Meter or Serial, only one should be enabled at a time.
    #    print(" main loop starting up UDP!")
    #    app.udp_meter = UDP_Meter()
    #    app.udp_meter.start()
        #pass 
    app.mainloop()      # start the GUI

if __name__ == '__main__':
    port_name = ""
    
    #Program Startup happens here before the main app window is opened

    # Several support functions
    def validate_provided_port_name(port_name):
        #  List available ports for info
        print("Scanning for USB serial device matching cmd line provided port name {} (if any)\n" .format(port_name))    
        try:
            ports = cports.comports()
            print("Listing all serial devices found, looking for a USB port\n")
            for port in ports:
                port_to_use = str(port[0])
                print("Port found: " + str(port))
                if port_name == port_to_use:
                    if is_usb_serial_port(port):
                        print("Found a USB Port Match: " + str(port))
                        return 1
                    print("Error: {} is not a USB Port" .format(port))
            if port_name.startswith("/dev/serial/by-id/") and os.path.exists(port_name):
                print("Found a Linux serial-by-id Port Match: " + port_name)
                return 1
            print("\r\nCommand line supplied COM Port is not a valid USB serial port (format 'COMX', '/dev/ttyACMX', or '/dev/ttyUSBX') - See list below\n")
            return 0
        except Exception as e:
            print("Error getting serial ports list: " + str(e))
            return 0

    # Interact with user in a popup GUI box to select a valid USB serial port if none named on the cmd line.
    def com_box():
        global comms 
        global myRig_meter_ID
        global IPADDR_OF_METER

        config_path = [read_last_config_path()]   # list so nested handlers can rebind it

        def ComPortSelect(event):              
            global comms
            port_name = None
            index_list = listbox.curselection()      
            if (index_list != ()):            
                port = index_list[0]
                previous_comms = comms
                port_name = ask_for_input(port+1)   # +1 is to match the cmd line dialog that adjust the displayed list starting with 1, not 0
                if port_name is None or port_name != listbox.get(port):
                    comms = previous_comms
                    listbox.selection_clear(0, END)
                    for idx in range(listbox.size()):
                        if listbox.get(idx) == com_port_var.get():
                            listbox.selection_set(idx)
                            break
                    tkinter.messagebox.showerror(
                        "Serial port selection", "The available ports changed. Please reopen the selection dialog.",
                        parent=dialog)
                    return
                com_port_var.set(port_name)                          
                listbox_label.configure(text='USB Port: {}' .format(com_port_var.get()))                
            else:
                com_port_var.set("")   
            print("listbox port_name value =", com_port_var.get())

        def MeterID_Select(event): 
            global myRig_meter_ID

            myRig_meter_ID_list = meterid_listbox.curselection()
            if (myRig_meter_ID_list != ()):
                myRig_meter_ID = str(myRig_meter_ID_list[0] + 100)                
                meterid_listbox.configure(selectbackground="BLUE")
                meterid_label.configure(text='Meter ID: {}' .format(myRig_meter_ID))
                print("listbox meter ID value =", myRig_meter_ID)

        def apply_config(cfg):
            global myRig_meter_ID
            port = str(cfg.get("port", ""))
            if port:
                for idx in range(listbox.size()):
                    if listbox.get(idx) == port:
                        listbox.selection_clear(0, END)
                        listbox.selection_set(idx)
                        com_port_var.set(port)
                        listbox_label.configure(text='USB Port: {}' .format(port))
                        break
            meter_id = str(cfg.get("meter_id", ""))
            if meter_id.isdigit() and 100 <= int(meter_id) < 120:
                myRig_meter_ID = meter_id
                idx = int(meter_id) - 100
                meterid_listbox.selection_clear(0, END)
                meterid_listbox.selection_set(idx)
                meterid_listbox.see(idx)
                meterid_label.configure(text='Meter ID: {}' .format(meter_id))
            ip_var.set(str(cfg.get("meter_ip", "")))
            config_path_var.set(config_path[0])
            config_entry.xview_moveto(1)

        def Browse():
            path = askopenfilename(parent=dialog, title="Open startup config file",
                                   initialdir=os.path.dirname(config_path[0]),
                                   filetypes=[("JSON config", "*.json"), ("All files", "*.*")])
            if path:
                config_path[0] = path
                apply_config(read_startup_config(path))

        def Select_done():
            global IPADDR_OF_METER
            ip_text = ip_var.get().strip()
            if ip_text and not valid_ip_address(ip_text):
                tkinter.messagebox.showerror("Invalid IP address",
                    "Meter IP must be a dotted IPv4 address such as {}" .format(IPADDR_OF_METER),
                    parent=dialog)
                return
            cfg = read_startup_config(config_path[0])
            try:
                profile = station_profiles.startup_profile(
                    cfg, current_station_profile(), com_port_var.get(), myRig_meter_ID, ip_text)
            except ValueError as error:
                tkinter.messagebox.showerror("Invalid profile", str(error), parent=dialog)
                return
            if not write_startup_config(config_path[0], com_port_var.get(), myRig_meter_ID, ip_text):
                tkinter.messagebox.showerror("Startup configuration",
                    "Could not save the selected configuration; see the debug log.", parent=dialog)
                return
            write_last_config_path(config_path[0])
            apply_station_profile(profile, config_path[0])
            close_dialog()

        def close_dialog():
            save_window_position(dialog, last_dialog_position, STARTUP_WINDOW_POSITION_FILE)
            dialog.destroy()

        dialog = tk.Tk()
        dialog.title("RF Wattmeter Remote")         
        width = 420
        height = 215
        x = 400
        y = 100
        position = read_window_position(dialog, STARTUP_WINDOW_POSITION_FILE)
        if position is not None:
            x, y = position
        dialog.geometry('%dx%d+%d+%d' % (width, height, x, y))
        dialog.update_idletasks()
        last_dialog_position = [dialog.winfo_x(), dialog.winfo_y()]
        dialog.bind("<Configure>", lambda event: remember_window_position(
            dialog, event, last_dialog_position), add="+")
        dialog.protocol("WM_DELETE_WINDOW", close_dialog)
        com_port_var=tk.StringVar()
        com_port_var.set("")
        ip_var=tk.StringVar()
        ip_var.set("")

        meterid_label = tk.Label(dialog, text='Meter ID: {}' .format(myRig_meter_ID), font=('Helvetica',12), padx=0, pady=6)
        meterid_label.place(x=180, y=0)                
        meterid_listbox = Listbox(dialog, font="16", selectmode = SINGLE, height=4, width=6, borderwidth=2)
        m = 0   
        for m in range(100,120):
            meterid_listbox.insert(END, m) 

        m -= 100
        if (m > 4):
            meterid_listscroll = Scrollbar(dialog, orient= VERTICAL)            
            meterid_listbox.config(yscrollcommand = meterid_listscroll.set)
            meterid_listscroll.config(command=meterid_listbox.yview) 
            meterid_listscroll.place(x=240, y=40, height=100) # Meter ID scroll bar size and place  

        # defining a function that will get the comp port choice and print it on the screen  (GUI List box)
        listbox_label = tk.Label(dialog, text='USB Port: {}' .format(com_port_var.get()), font=('Helvetica',12), padx=0, pady=6)
        listbox_label.place(x=20, y=0)  
        listbox = Listbox(dialog, font="16", selectmode = SINGLE, height=4, width=12, borderwidth=2)

        ports = []
        i = 0
        ports.append("UDP") 
        i = 1
        for n, port_info in enumerate(sorted(cports.comports()), 1):
            port, desc, hwid = port_info[0], port_info[1], port_info[2]
            if is_usb_serial_port(port_info):
                i += n
                if i > 1000: print(hwid)    # just gets rid of unused var error, does nothing for us here.
                ports.append(port)
                sys.stderr.write('*--- {:2}: {:20} {!r}\n'.format(i, port, desc))
        for p in ports:
            listbox.insert(END, p)           
        if (len(ports) > 4):
            listscroll = Scrollbar(dialog, orient= VERTICAL)            
            listbox.config(yscrollcommand = listscroll.set)
            listscroll.config(command=listbox.yview) 
            listscroll.place(x=120, y=40, height=100) # USB comm port selector scroll bar size
        
        if (len(ports) > 0):
            com_port_var.set(ports[0])                    
        listbox_label.configure(text='USB Port: {}' .format(com_port_var.get()))        
        listbox.bind("<ButtonRelease-1>", ComPortSelect) 
        meterid_listbox.bind("<ButtonRelease-1>", MeterID_Select)
        listbox.place(x=20, y=40, height=100)   #, width=80 ) 
        meterid_listbox.place(x=180, y=40, height=100) # meter ID listbox 
        listbox.selection_set(first=0)

        ip_label = tk.Label(dialog, text='Meter IP (blank = {}):' .format(IPADDR_OF_METER), font=('Helvetica',10))
        ip_label.place(x=20, y=142)
        ip_entry = tk.Entry(dialog, textvariable=ip_var, font=('Helvetica',10), width=15)
        ip_entry.place(x=230, y=144)

        config_label = tk.Label(dialog, text='Config:', font=('Helvetica',8))
        config_label.place(x=20, y=170)
        config_path_var = tk.StringVar()
        config_entry = tk.Entry(dialog, textvariable=config_path_var, state='readonly', font=('Helvetica',8))
        config_entry.place(x=68, y=168, height=24, width=257)
        browse_btn = tk.Button(dialog, text='Browse...', font=('Helvetica',9), command = Browse)
        browse_btn.place(x=335, y=168, height=24, width=70)

        apply_config(read_startup_config(config_path[0]))   # reuse selections from the last config file

        submit_btn = tk.Button(dialog, text='OK', font="16", command = Select_done)
        submit_btn.place(x=330, y=56, height=50, width=50)  # meter id and comm select OK button placement and size
        
        dialog.mainloop()
        port_name = com_port_var.get()
        return port_name 

    def ask_for_input(port_listbox):
        global comms
        global hide_titlebar          
        """
        Show a list of ports and ask the user for a choice. To make selection
        easier on systems with long device names, also allow the input of an
        index.
        """
        sys.stderr.write('\n--- Choose an available USB port to connect to your RF Power Meter:\n')        
        ports = []
        i = 0
        ports.append("UDP") 
        sys.stderr.write('--- {:2}: {:20} {!r}\n'.format(1, "UDP", "Use UDP over Ethernet"))
        i = 1
        for n, port_info in enumerate(sorted(cports.comports()), 1):
            port, desc, hwid = port_info[0], port_info[1], port_info[2]
            if is_usb_serial_port(port_info):
                    i += n
                    if i > 1000: print(hwid)    # just gets rid of unused var error, does nothing for us here.
                    ports.append(port)           
                    sys.stderr.write('--- {:2}: {:20} {!r}\n'.format(i, port, desc))
            
        #while True:  (for cmd line usage)
        #port = input('--- Enter port index number from list or any other key to continue without serial comms: ')       
        port = port_listbox        
        try:                
            index = int(port) - 1
            if not 0 <= index < len(ports):
                sys.stderr.write('--- Invalid index!\n')
                return None   #continue
            port_name = ports[index]
            comms = False
            return port_name
        except ValueError:
            print("  Starting with serial comms OFF ")        
            comms = None        # continue with comms off.
            port_name = None
            return None
        #else:
            #port = ports[index] 
        #    port_name = None
        #   return None

    # This is the actual startup code that calls the functions above as needed.  
    # Supports --profile <name|path> plus legacy positional args [port] [meter_id] [HIDE].
    station_profiles.ensure_sample_profiles(APP_DIR)
    try:
        cli_args = station_profiles.parse_cli_args(sys.argv, APP_DIR)
    except (OSError, ValueError) as cli_error:
        print("Profile/CLI error: {}".format(cli_error))
        sys.exit(2)

    port_name = None
    if cli_args["profile_path"]:
        loaded_prof = station_profiles.load_profile(cli_args["profile_path"])
        apply_station_profile(loaded_prof, cli_args["profile_path"])
        port_name = loaded_prof["port"]
        print("Loaded station profile '{}' from {}".format(loaded_prof["profile_name"], cli_args["profile_path"]))

    if cli_args["meter_id"]:
        myRig_meter_ID = cli_args["meter_id"]
    print("Meter ID now set to : " + myRig_meter_ID)

    if cli_args["port"]:
        port_name = cli_args["port"]
        print("COM port name provided: " + port_name)

    if port_name:
        if validate_provided_port_name(port_name) or port_name == "UDP":
            comms = False
        else:
            port_name = com_box()
    else:
        port_name = com_box()

    if cli_args["hide_titlebar"]:
        hide_titlebar = TRUE

    if not ACTIVE_PROFILE_PATH:
        for _pp in station_profiles.list_profiles(APP_DIR):
            try:
                _p = station_profiles.load_profile(_pp)
            except (OSError, ValueError):
                continue
            if _p["meter_id"] == myRig_meter_ID and (not _p["meter_ip"] or _p["meter_ip"] == IPADDR_OF_METER):
                myRig = _p["profile_name"][:station_profiles.MAX_PROFILE_NAME_LEN]
                break

    print("Meter ID final value set to  : " + myRig_meter_ID)
    print("Com Port final value set to : ", port_name)

    if (port_name == "UDP"):
        comms = None   
        ser = None
        print("  Starting with serial comms OFF, will use UDP if available ") 
    elif (port_name != ""):
        comms = False   

    if (comms == False):
        try:
            print ("Port {} will be used" .format(port_name))
            print("Opening USB serial Port: " , port_name)
            ser = serial.Serial(
                port=port_name,
                baudrate=115200,
                parity=serial.PARITY_NONE,
                bytesize=serial.EIGHTBITS,
                stopbits=serial.STOPBITS_ONE,
                xonxoff=False,
                rtscts=False,
                timeout=1
            )                        
            if ser: 
                print("Testing port by closing")
                try:
                    ser.close()             
                except:
                    print(" Cannot open serial port") 
                    comms = None
                    port_name = "UDP"
            print("** Started up Serial Port communication thread **")
        except:
            print(" ERROR: Serial port in Use, using ethernet UDP is available")
            comms = None  
            port_name = "UDP"
            ser = None

    myTitle += " - " + port_name + " - Meter ID=" + myRig_meter_ID
       
main()      # start main app GUI and threads