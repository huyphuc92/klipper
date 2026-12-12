# Simulated heaters, fans and endstops for EtherCAT dry runs
#
# Copyright (C) 2026  huyphuc92
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Lets a full printer config (heaters, fans, endstops) run without that
# hardware, so slicer G-code can be printed "in the air" to test the
# EtherCAT servo axes.  Add [ethercat_sim] near the top of printer.cfg
# (before [heater_bed] and [fan]) and use:
#   heater_pin: ecatsim:<any name>      (heaters, fans, output pins)
#   sensor_type: ethercat_sim           (temperature of that heater)
#   endstop_pin: ecatsim:<any name>     (axes homed with homing_override)
import logging, random

KELVIN_TO_CELSIUS = -273.15
REPORT_TIME = 0.300

# Output pin that only records its value
class SimOutputPin:
    def __init__(self, sim, mcu, name):
        self._mcu = mcu
        self.name = name
        self.value = 0.
        self.shutdown_value = 0.
    def get_mcu(self):
        return self._mcu
    def setup_max_duration(self, max_duration):
        pass
    def setup_cycle_time(self, cycle_time, hardware_pwm=False):
        pass
    def setup_start_value(self, start_value, shutdown_value, is_static=False):
        self.value = start_value
        self.shutdown_value = shutdown_value
    def set_pwm(self, print_time, value, cycle_time=None):
        self.value = max(0., min(1., value))
    def set_digital(self, print_time, value):
        self.value = 1. if value else 0.
    def handle_shutdown(self):
        self.value = self.shutdown_value

# Endstop that never triggers (use homing_override)
class SimEndstop:
    def __init__(self, mcu, name):
        self._mcu = mcu
        self.name = name
        self._steppers = []
    def get_mcu(self):
        return self._mcu
    def add_stepper(self, stepper):
        self._steppers.append(stepper)
    def get_steppers(self):
        return list(self._steppers)
    def home_start(self, print_time, sample_time, sample_count, rest_time,
                   triggered=True):
        raise self._mcu.get_printer().command_error(
            "ecatsim:%s is a simulated endstop - home this axis with"
            " [homing_override] and SET_KINEMATIC_POSITION" % (self.name,))
    def home_wait(self, home_end_time):
        return 0.
    def query_endstop(self, print_time):
        return 0

# Thermal model of a heater driven by a SimOutputPin
class SimHeaterSensor:
    def __init__(self, config, sim):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.sim = sim
        self.pin_name = config.get('heater_pin').split(':')[-1].strip()
        self.power = config.getfloat('sim_power', 40., above=0.)
        self.capacity = config.getfloat('sim_heat_capacity', 15., above=0.)
        self.loss = config.getfloat('sim_heat_loss', 0.12, above=0.)
        self.sensor_lag = config.getfloat('sim_sensor_lag', 1.5, minval=0.)
        self.noise = config.getfloat('sim_noise', 0.05, minval=0.)
        self.ambient = config.getfloat('sim_ambient', 25.)
        self.block_temp = self.sensor_temp = self.ambient
        self.min_temp = self.max_temp = 0.
        self._callback = None
        self.last_time = None
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
    def setup_minmax(self, min_temp, max_temp):
        self.min_temp = min_temp
        self.max_temp = max_temp
    def setup_callback(self, cb):
        self._callback = cb
    def get_report_time_delta(self):
        return REPORT_TIME
    def _handle_connect(self):
        if self.printer.get_start_args().get('debugoutput') is not None:
            return
        self.reactor.register_timer(self._sample, self.reactor.NOW)
    def _sample(self, eventtime):
        pin = self.sim.lookup_output(self.pin_name)
        dt = REPORT_TIME if self.last_time is None else min(
            eventtime - self.last_time, 2.)
        self.last_time = eventtime
        pwm = pin.value if pin is not None else 0.
        heat = pwm * self.power - (self.block_temp - self.ambient) * self.loss
        self.block_temp += heat * dt / self.capacity
        if self.sensor_lag:
            self.sensor_temp += ((self.block_temp - self.sensor_temp)
                                 * min(1., dt / self.sensor_lag))
        else:
            self.sensor_temp = self.block_temp
        temp = self.sensor_temp + random.gauss(0., self.noise)
        mcu = self.sim.get_mcu()
        read_time = mcu.estimated_print_time(eventtime)
        if self._callback is not None:
            self._callback(read_time, temp)
        return eventtime + REPORT_TIME
    def get_status(self, eventtime):
        return {'temperature': round(self.sensor_temp, 2)}

class EtherCATSim:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.mcu_name = config.get('mcu', 'mcu')
        self._mcu = None
        self.outputs = {}
        self.endstops = {}
        ppins = printer.lookup_object('pins')
        ppins.register_chip('ecatsim', self)
        pheaters = printer.load_object(config, 'heaters')
        pheaters.add_sensor_factory(
            'ethercat_sim', (lambda cfg: SimHeaterSensor(cfg, self)))
        printer.register_event_handler("klippy:shutdown",
                                       self._handle_shutdown)
    def get_mcu(self):
        if self._mcu is None:
            import mcu
            self._mcu = mcu.get_printer_mcu(self.printer, self.mcu_name)
        return self._mcu
    def get_printer(self):
        return self.printer
    def setup_pin(self, pin_type, pin_params):
        name = pin_params['pin']
        if pin_type in ('pwm', 'digital_out'):
            if name not in self.outputs:
                self.outputs[name] = SimOutputPin(self, self.get_mcu(), name)
            return self.outputs[name]
        if pin_type == 'endstop':
            if name not in self.endstops:
                self.endstops[name] = SimEndstop(self.get_mcu(), name)
            return self.endstops[name]
        raise self.printer.config_error(
            "ecatsim pins do not support '%s' (pin %s)" % (pin_type, name))
    def lookup_output(self, name):
        return self.outputs.get(name)
    def _handle_shutdown(self):
        for pin in self.outputs.values():
            pin.handle_shutdown()
        logging.info("ethercat_sim: outputs off")

def load_config(config):
    return EtherCATSim(config)
