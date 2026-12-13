"""Project behaviour of the aircraft AI, kept out of the sandbox's MachineDevice.py.

MiusIAControlDevice replaces the sandbox's AircraftIAControlDevice (see
Machines.py). Compared with the original it
- sends telemetry for every aircraft (telemetry.py),
- flies lower (altitude limits for the MIUS),
- in a fight, does not shoot or go home: it keeps its place in the formation
  around the target (pursuit.py), steering by the true position of the target
  or, with "follow", by the estimate of the tracker and its own GPS position.
"""
import harfang as hg

import pursuit
import telemetry
from MachineDevice import AircraftIAControlDevice, ControlDevice


class MiusIAControlDevice(AircraftIAControlDevice):
    def __init__(self, name, machine, inputs_mapping_file, control_mode=ControlDevice.CM_KEYBOARD, start_state=False):
        AircraftIAControlDevice.__init__(self, name, machine, inputs_mapping_file, control_mode, start_state)
        self.IA_altitude_min = 200
        self.IA_altitude_safe = 500
        self.telemetry = telemetry.TelemetrySender()

    def update(self, dts):
        self.telemetry.update(self.machine, dts)
        AircraftIAControlDevice.update(self, dts)

    def update_IA_fight(self, aircraft, dts):
        td = aircraft.get_device("TargettingDevice")
        autopilot = aircraft.devices["AutopilotControlDevice"]
        if autopilot is None:
            return
        if "Gear" in aircraft.devices and aircraft.devices["Gear"] is not None:
            gear = aircraft.devices["Gear"]
            if gear.activated:
                gear.deactivate()
        autopilot.set_autopilot_speed(-1)
        speed = aircraft.get_linear_speed() * 3.6  # km/h
        aircraft.set_brake_level(0)
        if speed < aircraft.minimum_flight_speed:
            if not self.IA_flag_speed_correction:
                self.IA_flag_speed_correction = True
                aircraft.set_flaps_level(1)
                aircraft.set_thrust_level(1)
                aircraft.activate_post_combustion()
                autopilot.set_autopilot_altitude(aircraft.get_altitude())
                autopilot.set_autopilot_heading(aircraft.heading)
            return

        self.IA_flag_speed_correction = False
        aircraft.set_flaps_level(0)
        alt = aircraft.get_altitude()
        if td.target_id <= 0:
            return
        if self.IA_flag_position_correction:
            if aircraft.playfield_distance < aircraft.playfield_safe_distance / 2:
                self.IA_flag_position_correction = False
        elif self.IA_flag_altitude_correction:
            self.IA_flag_go_to_target = False
            autopilot.set_autopilot_altitude(self.IA_altitude_safe)
            if self.IA_altitude_safe - 100 < alt < self.IA_altitude_safe + 100:
                self.IA_flag_altitude_correction = False
        else:
            self.follow_target(aircraft, td, autopilot, alt)

        if aircraft.playfield_distance > aircraft.playfield_safe_distance:
            v = aircraft.parent_node.GetTransform().GetPos() * -1
            self.IA_position_correction_heading = aircraft.calculate_heading(hg.Normalize(v * hg.Vec3(1, 0, 1)))
            autopilot.set_autopilot_heading(self.IA_position_correction_heading)
            self.IA_flag_position_correction = True

        if alt < self.IA_altitude_min or alt > self.IA_altitude_max:
            self.IA_flag_altitude_correction = True

    def follow_target(self, aircraft, td, autopilot, alt):
        ally_pos = aircraft.parent_node.GetTransform().GetPos()
        true_pos = td.targets[td.target_id - 1].get_parent_node().GetTransform().GetPos()

        # With "follow" the estimate of the tracker replaces the true position
        position, source = pursuit.target_position((true_pos.x, true_pos.y, true_pos.z), telemetry.tracker,
                                                   self.telemetry.time)
        target_altitude = position[1] if source == "estimate" else td.target_altitude
        self.telemetry.guidance = source

        own, _ = pursuit.own_position(aircraft.name, (ally_pos.x, ally_pos.y, ally_pos.z), telemetry.tracker)
        steer = pursuit.command(aircraft.name, own, position)
        if steer is not None:
            autopilot.set_autopilot_heading(steer[0])
            autopilot.set_autopilot_speed(steer[1])

        self.IA_flag_go_to_target = True
        # The height difference is seen from the believed own position. It is added to
        # the true altitude, because the autopilot holds that one.
        autopilot.set_autopilot_altitude(alt + (target_altitude - own[1]) / 10)
