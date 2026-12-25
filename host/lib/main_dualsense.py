"""4WSネットワークGUIのDualSense入力、デッドゾーンと許可操作を扱う。"""

import math
import os
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class Sample:
    left_x: int = 0
    left_y: int = 0
    right_x: int = 0
    right_y: int = 0
    r1: bool = False
    l1: bool = False
    cross: bool = False
    triangle: bool = False
    options: bool = False
    up: bool = False
    down: bool = False
    left: bool = False
    right: bool = False
    triggers: tuple = (0, 0)
    buttons: tuple = ()
    circle: bool = False
    square: bool = False


@dataclass(frozen=True)
class Intent:
    vx: float = 0.0
    vy: float = 0.0
    heading: float = 0.0  # R1で駆動を許可した時の前方を0 rad、左を正とする。
    enabled: bool = False
    toggle_frame: bool = False
    calibrate: bool = False
    dribble: bool = False
    kick: int = 0  # 1はストレート、2はチップ。両方を離すまで再要求しない。


def stick(x, y):
    """円形の不感帯で中心の遊びを吸収し、不感帯の外を連続的に伸ばす。"""
    x, y = x / 32768.0, y / 32768.0
    radius = math.hypot(x, y)
    if radius <= .15:
        return 0.0, 0.0
    scale = (min(radius, 1.0) - .15) / (.85 * radius)
    return x * scale, y * scale


class PadControl:
    def __init__(self):
        self.reset()

    def reset(self):
        self.enabled = self.neutral_seen = False
        self.heading = 0.0
        self.previous_r1 = self.previous_triangle = True
        self.options_ready = False
        self.kick_button = 0
        self.kick_ready = False

    def update(self, sample, *, can_drive, can_calibrate, now):
        if sample is None:
            self.reset()
            return Intent()
        left, forward = stick(-sample.left_x, -sample.left_y)
        dpad = (sample.up, sample.down, sample.left, sample.right)
        neutral = not (left or forward or any(stick(sample.right_x, sample.right_y)) or any(dpad))
        if any(dpad):
            # 十字キーは並進だけを上書きし、右スティックの方位指定は独立させる。
            left = forward = 0.0
            if sum(dpad) == 1:
                forward = float(sample.up) - float(sample.down)
                left = float(sample.left) - float(sample.right)
        released = not (sample.cross or sample.triangle or sample.circle or sample.square)
        if not can_drive or sample.options or sample.l1:
            self.enabled = self.neutral_seen = False
        elif not sample.r1:
            self.enabled = False
            self.neutral_seen = neutral and released
        elif not self.previous_r1:
            self.enabled = self.neutral_seen and neutral and released
            self.neutral_seen = False
        self.previous_r1 = sample.r1

        # 中心付近で方向が不安定になるため、半径の半分以上でのみ目標を更新する。
        if not self.enabled:
            self.heading = 0.0
        elif math.hypot(sample.right_x, sample.right_y) >= 16384:
            self.heading = math.atan2(-sample.right_x, -sample.right_y)

        idle = not sample.r1 and neutral and not (sample.cross or sample.circle or sample.square or sample.l1)
        toggle = idle and sample.triangle and not self.previous_triangle
        self.previous_triangle = sample.triangle
        # 接続・復帰時の押しっぱなしや、中止後の自動再開を避ける。
        if not sample.options:
            self.options_ready = True
        elif not (idle and not sample.triangle and can_calibrate):
            self.options_ready = False
        calibrate = sample.options and self.options_ready

        scale = 1.0 if self.enabled else 0.0
        # 通信スレッドとGUIの周期がずれても、押下状態はMainの立ち上がり判定まで維持する。
        button = int(sample.cross) + 2 * int(sample.triangle)
        if not self.enabled or not button:
            self.kick_button = 0
            self.kick_ready = self.enabled and not button
        elif self.kick_ready:
            self.kick_button = button if button in (1, 2) else 0
            self.kick_ready = False
        elif button != self.kick_button:
            self.kick_button = 0
        return Intent(forward * scale, left * scale, self.heading, self.enabled, toggle, calibrate,
                      bool(self.enabled and sample.circle), self.kick_button)


def _is_dualsense(name, guid):
    # Windowsの「Wireless Controller」は他機種でも使われる。SDL GUIDのVID/PIDを照合する。
    return ("dualsense" in name.lower() or "ps5" in name.lower()
            or guid[8:24].lower() in ("4c050000e60c0000", "4c050000f20d0000"))


def _windows_path(index):
    """pygame-ceが公開していないHIDパスを読み込み済みのSDL2から取得する。"""
    import ctypes

    try:
        module = ctypes.windll.kernel32.GetModuleHandleW
        module.restype = ctypes.c_void_p
        handle = module("SDL2.dll")
        if handle:
            path = ctypes.CDLL("SDL2.dll", handle=handle).SDL_JoystickPathForIndex
            path.restype = ctypes.c_char_p
            return (path(index) or b"").lower()
    except (AttributeError, OSError):
        pass
    return b""


def _connection(index, guid):
    # WindowsのSDL HIDAPIではBluetoothでもGUID先頭が0300になる。
    if os.name == "nt":
        path = _windows_path(index)
        if b"{00001124-0000-1000-8000-00805f9b34fb}" in path:
            return "Bluetooth"
        if b"hid#vid_054c&pid_" in path and b"&mi_" in path:
            return "USB"
        return None
    return {"0500": "Bluetooth", "0300": "USB"}.get(guid[:4])


class DualSense:
    """SDLの標準マッピングで物理ボタンとスティックを読み取る。"""

    def __init__(self):
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
        os.environ.setdefault("SDL_JOYSTICK_HIDAPI_PS5", "1")
        os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
        import pygame
        from pygame._sdl2 import controller

        self.pygame, self.controller = pygame, controller
        pygame.display.init()
        controller.init()
        self.device = None
        self.name = None
        self.next_scan = 0.0

    def poll(self):
        p, api = self.pygame, self.controller
        try:
            p.event.clear()
            if self.device is not None and not self.device.attached():
                self.drop()
                return None
            if self.device is None:
                now = time.monotonic()
                if now < self.next_scan:
                    return None
                self.next_scan = now + .5
                matches = []
                for index in range(api.get_count()):
                    if api.is_controller(index):
                        candidate = api.Controller(index)
                        name = candidate.name or ""
                        guid = candidate.as_joystick().get_guid()
                        if _is_dualsense(name, guid):
                            matches.append((candidate, _connection(index, guid)))
                        else:
                            candidate.quit()
                if len(matches) != 1:
                    for candidate, _ in matches:
                        candidate.quit()
                    return None
                self.device, connection = matches[0]
                self.name = self.device.name or "DualSense"
                if connection:
                    self.name += f"（{connection}）"
                # 接続直後のSDLの初期値（全ボタン解放）でR1操作を許可しない。
                self.ready_at = time.monotonic() + .1
            if time.monotonic() < self.ready_at:
                return None
            device = self.device
            return Sample(device.get_axis(p.CONTROLLER_AXIS_LEFTX), device.get_axis(p.CONTROLLER_AXIS_LEFTY),
                          device.get_axis(p.CONTROLLER_AXIS_RIGHTX), device.get_axis(p.CONTROLLER_AXIS_RIGHTY),
                          device.get_button(p.CONTROLLER_BUTTON_RIGHTSHOULDER),
                          device.get_button(p.CONTROLLER_BUTTON_LEFTSHOULDER), device.get_button(p.CONTROLLER_BUTTON_A),
                          device.get_button(p.CONTROLLER_BUTTON_Y), device.get_button(p.CONTROLLER_BUTTON_START),
                          circle=bool(device.get_button(p.CONTROLLER_BUTTON_B)),
                          square=bool(device.get_button(p.CONTROLLER_BUTTON_X)),
                          up=bool(device.get_button(p.CONTROLLER_BUTTON_DPAD_UP)),
                          down=bool(device.get_button(p.CONTROLLER_BUTTON_DPAD_DOWN)),
                          left=bool(device.get_button(p.CONTROLLER_BUTTON_DPAD_LEFT)),
                          right=bool(device.get_button(p.CONTROLLER_BUTTON_DPAD_RIGHT)),
                          triggers=(device.get_axis(p.CONTROLLER_AXIS_TRIGGERLEFT),
                                    device.get_axis(p.CONTROLLER_AXIS_TRIGGERRIGHT)),
                          buttons=tuple(bool(device.get_button(index)) for index in range(15)))
        except p.error:
            self.drop()
            return None

    def drop(self):
        device, self.device, self.name = self.device, None, None
        if device is not None:
            device.quit()

    def close(self):
        self.drop()
        self.controller.quit()
        self.pygame.display.quit()
