# -*- coding: utf-8 -*-
"""Motor backend abstraction: direct (Pico pinout) or uart (Pico board)."""
import sys
import os

# ensure lib/ and root are importable
for p in ("/", "/lib", "lib"):
    if p not in sys.path:
        try:
            sys.path.insert(0, p)
        except Exception:
            pass

from rc.config import DRIVE_MODE, MAX_POWER


class Backend:
    def move(self, vx, vy, power, om):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class DirectBackend(Backend):
    def __init__(self):
        import omni
        mc = __import__("MotorConfig")
        # MotorConfig exposes EN_LIST/PH_LIST
        try:
            ens = mc.EN_LIST
            phs = mc.PH_LIST
        except AttributeError:
            ens = [mc.EN_1, mc.EN_2, mc.EN_3, mc.EN_4]
            phs = [mc.PH_1, mc.PH_2, mc.PH_3, mc.PH_4]
        self.omni = omni.Omni(ens, phs)
        print("motor_backend: direct mode ready")

    def move(self, vx, vy, power, om):
        self.omni.move(vx, vy, power, om)

    def stop(self):
        self.omni.stop()


class UartBackend(Backend):
    def __init__(self):
        from UART_2W import Pico2WUART
        self.uart = Pico2WUART()
        self._kick_id = 0
        print("motor_backend: uart mode ready")

    def move(self, vx, vy, power, om):
        # map power (duty) -> speed factor not exact; send vx/vy/omega scaled
        # Pico side expects vx,vy,omega as int16 (fixed point). Use scaled ints.
        ivx = int(vx * 1000)
        ivy = int(vy * 1000)
        iom = int(om * 1000)
        spd = power / 65535.0 if power else 0.0
        # reuse protocol's command_timeout_ms default
        self.uart.send_command(vx=ivx, vy=ivy, omega=iom, dribbler=0,
                               kick_command=0, kick_id=0, control_mode=1,
                               host_error_status=0, command_timeout_ms=30)

    def stop(self):
        self.uart.send_command(vx=0, vy=0, omega=0, dribbler=0,
                               kick_command=0, kick_id=0, control_mode=1,
                               host_error_status=0, command_timeout_ms=30)


class NullBackend(Backend):
    def move(self, vx, vy, power, om):
        print("motor_backend: NULL (no backend) move ignored")
    def stop(self):
        pass


def create_backend():
    if DRIVE_MODE == "uart":
        try:
            return UartBackend()
        except Exception as e:
            print("motor_backend: uart init failed, fallback to direct:", e)
    try:
        return DirectBackend()
    except Exception as e:
        print("motor_backend: direct init failed:", e)
        try:
            return UartBackend()
        except Exception as e2:
            print("motor_backend: uart also failed:", e2)
            return NullBackend()


_backend_instance = None


def get_backend():
    global _backend_instance
    if _backend_instance is None:
        _backend_instance = create_backend()
    return _backend_instance