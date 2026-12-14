# Copyright (C) 2018-2021 Eric Kernin, NWNC HARFANG.

import harfang as hg
from master import Main
import data_converter as dc
import states
from Particles import *
import network_server as netws
import scenario
import telemetry
import flight_link
import environment
import pursuit
import time
import ctypes
import os
import sys
from os import path, getcwd
import json
from math import log, floor
import harfang.bin

# --------------- Inline arguments handler

main_name = sys.argv.pop(0)
use_range = True

for i in range(len(sys.argv)):
    cmd = sys.argv[i]
    if cmd == "network_port":
        try:
            nwport = int(sys.argv[i+1])
            netws.dogfight_network_port = nwport
            print("Network port:" + str(nwport))
        except:
            print("ERROR !!! Bad port format - network port must be a valid number !!!")
        i += 1
    elif cmd == "autostart":
        Main.flag_autostart = True
    elif cmd == "follow":  # the MIUS steer by the estimate
        pursuit.follow_estimate = True
    elif cmd == "split":  # all four aircraft on the screen
        Main.flag_split = True
    elif cmd == "sixdof":  # six_dof.py moves the aircraft
        flight_link.enabled = True
    elif cmd == "weather":  # weather NAME, for sixdof
        flight_link.weather = sys.argv[i + 1]
        if flight_link.weather not in environment.WEATHER:
            sys.exit("Unknown weather " + flight_link.weather)
    elif cmd == "run":  # run NUMBER of a Monte Carlo series
        flight_link.run = int(sys.argv[i + 1])
    elif cmd == "passive":  # no rangefinder
        use_range = False
    elif cmd == "scenario":
        Main.scenario = scenario.load(sys.argv[i + 1])
        Main.flag_repeatable = True
    elif cmd == "headless":  # headless FILE SECONDS, needs a scenario
        Main.headless = True
        record_file, record_seconds = sys.argv[i + 1], float(sys.argv[i + 2])

telemetry.start_tracking(use_range, flight_link.run)

# ---------------- Read config file:

file_name="../config.json"

file = open(file_name, "r")
json_script = file.read()
file.close()
if json_script != "":
    script_parameters = json.loads(json_script)
    Main.flag_OpenGL = script_parameters["OpenGL"]
    Main.flag_vr = script_parameters["VR"]
    Main.flag_fullscreen = script_parameters["FullScreen"]
    Main.resolution.x = script_parameters["Resolution"][0]
    Main.resolution.y = script_parameters["Resolution"][1]
    Main.antialiasing = script_parameters["AntiAliasing"]
    Main.flag_shadowmap = script_parameters["ShadowMap"]

if Main.headless:
    Main.flag_vr = Main.flag_fullscreen = Main.flag_sfx = False

# If the VR is enabled the main window becomes useless
# so we downsize it.
if Main.flag_vr:
    Main.resolution.x = 256
    Main.resolution.y = 256

# --------------- VR mode only under DirectX
if Main.flag_OpenGL:
    if Main.flag_vr:
        print("WARNING - VR mode only available under DirectX (OpenGL : False in Config.json) - VR is turned to OFF")
        Main.flag_vr = False

# --------------- Compile assets:
print("Compiling assets...")
if sys.platform == "linux" or sys.platform == "linux2":
    # assetc_cmd = [path.join(getcwd(), "../", "bin", "harfang", "bin", "assetc", "assetc"), "assets", "-quiet", "-progress"]
    # dc.run_command(assetc_cmd)
    harfang.bin.assetc('assets', '-api', 'GL')
else:
    if Main.flag_OpenGL:
        # dc.run_command("../bin/harfang/bin/assetc/assetc assets -api GL -quiet -progress")
        harfang.bin.assetc('assets', '-api', 'GL')
    else:
        # dc.run_command("../bin/harfang/bin/assetc/assetc assets -quiet -progress")
        harfang.bin.assetc('assets')


# --------------- Init system

hg.InputInit()
hg.WindowSystemInit()

hg.SetLogDetailed(False)

res_x, res_y = int(Main.resolution.x), int(Main.resolution.y)

hg.AddAssetsFolder(Main.assets_compiled)

# ------------------- Setup output window

def get_monitor_mode(width, height):
    monitors = hg.GetMonitors()
    for i in range(monitors.size()):
        monitor = monitors.at(i)
        f, monitorModes = hg.GetMonitorModes(monitor)
        if f:
            for j in range(monitorModes.size()):
                mode = monitorModes.at(j)
                if mode.rect.ex == width and mode.rect.ey == height:
                    print("get_monitor_mode() : Width %d Height %d" % (mode.rect.ex, mode.rect.ey))
                    return monitor, j
    return None, 0


Main.win = None
if Main.flag_fullscreen:
    monitor, mode_id = get_monitor_mode(res_x, res_y)
    if monitor is not None:
        Main.win = hg.NewFullscreenWindow(monitor, mode_id)

if Main.headless:
    Main.win = hg.NewWindow("Harfang", res_x, res_y, 32, hg.WV_Hidden)
elif Main.win is None:
    Main.win = hg.NewWindow(res_x, res_y)

if Main.flag_OpenGL:
    hg.RenderInit(Main.win, hg.RT_OpenGL)
else:
    hg.RenderInit(Main.win)

alias_modes = [hg.RF_MSAA2X, hg.RF_MSAA4X, hg.RF_MSAA8X, hg.RF_MSAA16X]
aa = alias_modes[min(3, floor(log(Main.antialiasing) / log(2)) - 1)]
hg.RenderReset(res_x, res_y, aa | hg.RF_MaxAnisotropy)

# -------------------- OpenVR initialization

if Main.flag_vr:
    if not Main.setup_vr():
        sys.exit()

# ------------------- Imgui for UI

imgui_prg = hg.LoadProgramFromAssets('core/shader/imgui')
imgui_img_prg = hg.LoadProgramFromAssets('core/shader/imgui_image')
hg.ImGuiInit(10, imgui_prg, imgui_img_prg)


# --------------------- Setup dogfight sim
hg.AudioInit()
Main.init_game()

node = Main.scene.GetNode("platform.S400")
nm = node.GetName()

# rendering pipeline
Main.pipeline = hg.CreateForwardPipeline()
hg.ResetClock()

# ------------------- Setup state:
Main.current_state = states.init_menu_state()
if Main.headless:
    more = {"physics": "sandbox"}
    if flight_link.enabled:
        more = {"physics": "six_dof", "weather": flight_link.weather, "run": flight_link.run}
    telemetry.record_to(record_file, sys.argv[sys.argv.index("scenario") + 1], **more)
    Main.destroy_players()
    Main.current_state = states.init_main_state()
    Main.set_renderless_mode(True)

# ------------------- Main loop:

while not Main.flag_exit:
    
        Main.update_inputs()
        
        if (not Main.flag_client_update_mode) or ((not Main.flag_renderless) and Main.flag_client_ask_update_scene):
            Main.update()
        else:
            time.sleep(1 / 120)
            
        Main.update_window()
        if Main.headless:
            if Main.timer >= record_seconds:
                telemetry.stop_recording()
                Main.flag_exit = True
        elif Main.flag_repeatable:
            Main.wait_for_next_step()


# ----------------- Exit:

if Main.flag_network_mode:
    netws.stop_server()

# Harfang's libraries crash while unloading once the user has closed the window
# (exit code 0xc0000409). Nothing is left to save here, so end without unloading.
sys.stdout.flush()
if sys.platform == "win32":
    kernel32 = ctypes.WinDLL("kernel32")
    kernel32.GetCurrentProcess.restype = ctypes.c_void_p
    kernel32.TerminateProcess(ctypes.c_void_p(kernel32.GetCurrentProcess()), 0)
os._exit(0)
