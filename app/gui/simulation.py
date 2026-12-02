"""In-process bridge to the C++ module and the planar demonstration model."""
import ctypes
import os
from pathlib import Path
import sys


class Config(ctypes.Structure):
    _fields_ = [(name, ctypes.c_double) for name in (
        'start_east', 'start_north', 'goal_east', 'goal_north',
        'speed', 'max_speed', 'reach_radius', 'wind_east', 'wind_north',
        'gps_noise', 'response_seconds')] + [('seed', ctypes.c_uint32)]


class State(ctypes.Structure):
    _fields_ = [(name, ctypes.c_double) for name in (
        'time_s', 'east', 'north', 'measured_east', 'measured_north',
        'velocity_east', 'velocity_north', 'target_east', 'target_north',
        'distance_to_goal', 'cross_track', 'max_cross_track')] + [
        ('steps', ctypes.c_uint32), ('outputs', ctypes.c_uint32), ('status', ctypes.c_int)]


def load_library():
    root = Path(__file__).resolve().parents[2]
    suffix = '.dylib' if sys.platform == 'darwin' else '.dll' if sys.platform == 'win32' else '.so'
    prefix = '' if sys.platform == 'win32' else 'lib'
    default = root / 'build' / f'{prefix}simulation_bridge{suffix}'
    path = Path(os.environ.get('TRAJECTORY_SIM_LIB', str(default)))
    try:
        lib = ctypes.CDLL(str(path))
    except OSError as exc:
        raise RuntimeError(f'Не знайдено бібліотеку симуляції: {path}. Зберіть проєкт через CMake.') from exc
    lib.simulation_create.argtypes = [ctypes.POINTER(Config)]
    lib.simulation_create.restype = ctypes.c_void_p
    lib.simulation_destroy.argtypes = [ctypes.c_void_p]
    for name in ('simulation_state', 'simulation_step'):
        function = getattr(lib, name)
        function.argtypes = [ctypes.c_void_p, ctypes.POINTER(State)]
        function.restype = ctypes.c_int
    for name in ('simulation_set_wind', 'simulation_gust'):
        function = getattr(lib, name)
        function.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]
        function.restype = ctypes.c_int
    return lib


class Simulation:
    def __init__(self, config, library=None):
        self.lib = library or load_library()
        self.handle = self.lib.simulation_create(ctypes.byref(config))
        if not self.handle:
            raise ValueError('Не вдалося створити сценарій: перевірте точки та межі параметрів.')

    def close(self):
        if self.handle:
            self.lib.simulation_destroy(self.handle)
            self.handle = None

    def _read(self, action):
        if not self.handle:
            raise RuntimeError('Симуляцію закрито.')
        state = State()
        if not getattr(self.lib, action)(self.handle, ctypes.byref(state)):
            raise RuntimeError('Модуль не прийняв дані симуляції.')
        return state

    def state(self):
        return self._read('simulation_state')

    def step(self):
        return self._read('simulation_step')

    def set_wind(self, east, north):
        if not self.handle or not self.lib.simulation_set_wind(self.handle, east, north):
            raise ValueError('Компоненти вітру мають бути від −15 до 15 м/с.')

    def gust(self, east, north):
        if not self.handle or not self.lib.simulation_gust(self.handle, east, north):
            raise ValueError('Компоненти пориву мають бути від −15 до 15 м/с.')
