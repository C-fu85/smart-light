#!/usr/bin/env python3
"""Pi 3B+ smart lamp: TCS34725 + LR7843 + SDEC LCD + mode button.

Uses apt packages python3-smbus and python3-gpiozero; no Blinka or venv.
Study 700 lx/5500 K, Work 500 lx/4500 K, Reading 300 lx/3000 K.
Keyboard 1/2/3 selects Study/Work/Reading; 2500..6500 sets custom K; q stops.
GPIO5 TTP223: single tap toggles lamp power; double tap cycles presets.
Lux feedback is active; fixed color mixes are the default.
Optional --cct-control feedback uses estimated CCT and needs color calibration.
GPIO18 warm / GPIO19 cool; normal total duty 5%..100%. Lux requires calibration.
Cool duty can be zero; nonzero cool output has a 2% floor within the total budget.
SDEC 16x2 parallel LCD is enabled by default; --no-lcd disables it.
Optional --ble enables iPhone BLE control (smart_lamp_ble.py required).
Optional --web enables a local Wi-Fi phone interface on port 8080.
"""
import argparse
from contextlib import ExitStack
import math
import os
from queue import Empty, SimpleQueue
import select
import signal
import sys
import time


ADDRESS = 0x29

LIGHTING_PRESETS = {
    "study": {"label": "Study", "number": 1, "target_lux": 700.0, "target_k": 5500, "warm_ratio": 0.5},
    "work": {"label": "Work", "number": 2, "target_lux": 500.0, "target_k": 4500, "warm_ratio": 0.0},
    "reading": {"label": "Reading", "lcd_label": "Read", "target_lux": 300.0,
                "number": 3, "target_k": 3000, "warm_ratio": 1.0},
}

KEYBOARD_HELP = ("鍵盤：1=學習 700 lx/5500 K，2=工作 500 lx/4500 K，"
                 "3=閱讀 300 lx/3000 K；輸入 2500–6500 自訂色溫（保留照度目標），"
                 "q=關燈結束，h=說明。每次輸入後按 Enter。")


class TouchGestures:
    """Debounce both levels, then classify completed touches by timestamps.

    Single waits after release; a second press inside the window reserves the
    gesture until that press is released. Raw edges can be drained in batches.
    """
    def __init__(self, window=0.6, debounce=0.03, initial_active=False,
                 release_debounce=0.12):
        self.window = window
        self.debounce = debounce
        self.release_debounce = max(debounce, release_debounce)
        self.raw = self.stable = bool(initial_active)
        self.changed_at = None
        self.pressed = False
        self.pending = None
        self.second = False
        self.ignore_until = 0.0

    def edge(self, active, timestamp):
        actions = self.flush(timestamp)
        active = bool(active)
        if active != self.raw:
            self.raw = active
            self.changed_at = timestamp if self.raw != self.stable else None
        return actions

    def flush(self, now):
        actions = []
        # A short LOW dropout while touched must not create a second tap.
        stable_time = self.debounce if self.raw else self.release_debounce
        if self.changed_at is not None and now >= self.changed_at + stable_time:
            started = self.changed_at
            accepted_at = started + stable_time
            self.stable = self.raw
            self.changed_at = None
            if self.stable:
                self.pressed = accepted_at >= self.ignore_until
                self.second = (self.pressed and self.pending is not None
                               and started <= self.pending + self.window)
            elif self.pressed:
                self.pressed = False
                if self.second:
                    actions.append("next")
                    self.pending = None
                    self.second = False
                    self.ignore_until = accepted_at + 0.15
                else:
                    self.pending = accepted_at
        # A candidate second press that began before the deadline must finish
        # debouncing before a single tap can be emitted.
        candidate_second = (self.raw and self.changed_at is not None
                            and self.pending is not None
                            and self.changed_at <= self.pending + self.window)
        if (self.pending is not None and not self.pressed and not candidate_second
                and now > self.pending + self.window):
            self.pending = None
            actions.append("toggle")
        return actions


def parse_keyboard_command(text):
    text = text.strip().lower()
    if not text:
        return None
    if text in ("q", "quit", "exit"):
        return ("quit", None)
    if text in ("h", "help", "?"):
        return ("help", None)
    if text in ("1", "2", "3"):
        presets_by_number = {str(info["number"]): key for key, info in LIGHTING_PRESETS.items()}
        return ("preset", presets_by_number[text])
    if text.endswith("k"):
        text = text[:-1].strip()
    try:
        kelvin = int(text)
    except ValueError:
        raise ValueError("請輸入 1、2、3、2500–6500（K）、h 或 q。") from None
    if not 2500 <= kelvin <= 6500:
        raise ValueError("自訂色溫範圍為 2500–6500 K。")
    return ("temperature", kelvin)


class KeyboardInput:
    """Nonblocking line input on the Pi terminal, including Python's REPL.

    Reading the fd directly avoids TextIO buffering hiding multiple pasted lines
    from select(). Handles CR Enter in raw-mode REPLs as well as normal LF/CRLF.
    No reader thread is left behind when the lamp stops.
    """
    def __init__(self, enabled=True):
        self.buffer = ""
        self.fd = None
        if enabled:
            try:
                if sys.stdin.isatty():
                    self.fd = sys.stdin.fileno()
            except (AttributeError, OSError, ValueError):
                pass

    def poll(self):
        if self.fd is None or not select.select([self.fd], [], [], 0)[0]:
            return []
        chunk = os.read(self.fd, 4096)
        if not chunk:
            self.fd = None
            return []
        lines = []
        for char in chunk.decode("utf-8", errors="replace"):
            if char in ("\r", "\n"):
                if self.buffer:
                    lines.append(self.buffer)
                self.buffer = ""
            elif char in ("\b", "\x7f"):
                self.buffer = self.buffer[:-1]
            elif char == "\x15":  # Ctrl+U clears a partially typed line
                self.buffer = ""
            else:
                self.buffer += char
        return lines


class ColorController:
    """Ramp to a preset, correct >=500 K errors quickly, then trim slowly."""
    def __init__(self, initial_mix=0.5, gain=0.00002, tolerance=150):
        self.mix = initial_mix
        self.gain = gain
        self.tolerance = tolerance
        self.transition_target = None

    def retarget(self, warm_ratio):
        if not math.isfinite(warm_ratio) or not 0 <= warm_ratio <= 1:
            raise ValueError("Warm ratio must be 0..1")
        self.transition_target = warm_ratio

    def update(self, measured_k, target_k, dt, fallback, active=True):
        dt = max(0.0, min(dt, 1.0))
        if not active:
            return self.mix
        if self.transition_target is not None:
            # At most ~1.7 seconds of active control for a full 0..1 mix ramp.
            # Ignore old-colour sensor lag during the ramp; trim afterwards.
            self.mix = approach(self.mix, self.transition_target, step=0.6 * dt)
            if self.mix == self.transition_target:
                self.transition_target = None
            return self.mix
        if measured_k is None or not math.isfinite(measured_k) or measured_k <= 0:
            self.mix = approach(self.mix, fallback, step=0.1 * dt)
        elif abs(measured_k - target_k) > self.tolerance:
            # Too cool (high K) -> increase warm fraction; too warm -> reduce it.
            error = measured_k - target_k
            fast = abs(error) >= 500
            gain = self.gain * (8 if fast else 1)
            rate = 0.3 if fast else 0.1
            change = max(-rate * dt, min(rate * dt, gain * error * dt))
            self.mix = max(0.0, min(1.0, self.mix + change))
        return self.mix


def next_preset(preset):
    order = tuple(LIGHTING_PRESETS)
    return order[(order.index(preset) + 1) % len(order)]


class LuxController:
    """Bounded integral feedback with deadband and an output slew limit.

    Keeps applied duty as the integrator state, so no hidden wind-up accumulates
    at the power limit. A changed setpoint continues from the current output.
    """
    def __init__(self, maximum=1.0, gain=0.0002, tolerance=20.0, minimum=0.05):
        if not 0 <= minimum <= maximum <= 1 or maximum <= 0:
            raise ValueError("Need 0 <= minimum <= maximum <= 1 and maximum > 0")
        self.maximum = maximum
        self.minimum = minimum
        self.gain = gain
        self.tolerance = tolerance
        self.duty = 0.0

    def update(self, measured_lux, target_lux, dt):
        if measured_lux is None or not math.isfinite(measured_lux) or measured_lux < 0:
            self.duty = 0.0
            return self.duty
        dt = max(0.0, min(dt, 1.0))
        self.duty = max(self.minimum, self.duty)
        error = target_lux - measured_lux
        if abs(error) > self.tolerance:
            change = max(-0.25 * dt, min(0.25 * dt, self.gain * error * dt))
            self.duty = max(self.minimum, min(self.maximum, self.duty + change))
        return self.duty


class LCD16x2:
    """Write-only 4-bit interface; LCD R/W MUST be tied to GND.

    BCM pins: RS=25, E=24, D4=23, D5=17, D6=27, D7=22.
    SDEC LMC-SSC2A16: LCD pin 1=+5V, pin 2=GND (verify PCB numbering).
    """
    def __init__(self):
        from gpiozero import DigitalOutputDevice

        self._resources = ExitStack()
        self._last_lines = [None, None]
        try:
            pins = []
            for number in (25, 24, 23, 17, 27, 22):
                pin = DigitalOutputDevice(number, initial_value=False)
                self._resources.callback(pin.close)
                self._resources.callback(pin.off)
                pins.append(pin)
            self.rs, self.enable, *self.data = pins
            time.sleep(0.05)
            # Three 8-bit function-set nibbles recover an unknown power-up state.
            for delay in (0.005, 0.0002, 0.0002):
                self._nibble(0x3)
                time.sleep(delay)
            self._nibble(0x2)  # enter 4-bit mode
            time.sleep(0.0002)
            for command in (0x28, 0x08, 0x01, 0x06, 0x0C):
                self.command(command)
        except BaseException:
            self._resources.close()
            raise

    def _nibble(self, value):
        self.enable.off()
        for bit, pin in enumerate(self.data):
            pin.value = bool(value & (1 << bit))
        time.sleep(0.000001)
        self.enable.on()
        time.sleep(0.000001)
        self.enable.off()
        time.sleep(0.000001)

    def _send(self, value, data=False):
        self.rs.value = data
        self._nibble(value >> 4)
        self._nibble(value & 0x0F)
        time.sleep(0.0001)

    def command(self, value):
        self._send(value)
        if value in (0x01, 0x02):
            time.sleep(0.002)

    def show(self, first, second):
        for row, text in enumerate((first, second)):
            line = str(text).encode("ascii", "replace").decode("ascii")[:16].ljust(16)
            if line != self._last_lines[row]:
                self.command(0x80 if row == 0 else 0xC0)
                for char in line:
                    self._send(ord(char), data=True)
                self._last_lines[row] = line

    def close(self):
        try:
            self.command(0x08)  # blank stale readings when the program stops
        finally:
            self._resources.close()


def read_raw(bus, timeout=2.0):
    """Return RGB/C counts; wait for the sensor's data-valid status."""
    deadline = time.monotonic() + timeout
    while not (bus.read_byte_data(ADDRESS, 0x93) & 1):
        if time.monotonic() >= deadline:
            raise TimeoutError("TCS34725 未回報有效資料（AVALID）")
        time.sleep(0.01)
    data = bus.read_i2c_block_data(ADDRESS, 0xB4, 8)
    if len(data) != 8:
        raise OSError("感測器資料不完整，預期 8 bytes")
    clear, red, green, blue = (
        data[i] | (data[i + 1] << 8) for i in range(0, 8, 2)
    )
    return red, green, blue, clear


def desired_duty(clear, dark, bright, maximum):
    """Relative ambient-light control; clear is a raw count, NOT lux."""
    if not math.isfinite(clear) or not 0 <= clear <= 65535:
        raise ValueError("Invalid TCS34725 clear count")
    if not 0 <= dark < bright <= 65535 or not 0 < maximum <= 1:
        raise ValueError("Invalid calibration or duty limit")
    fraction = max(0.0, min(1.0, (bright - clear) / (bright - dark)))
    return maximum * fraction


def approach(current, target, step=0.05):
    return current + max(-step, min(step, target - current))


def channel_duties(total, warm_ratio, min_cool=0.0):
    if not 0 <= total <= 1 or not 0 <= warm_ratio <= 1:
        raise ValueError("Duty and warm ratio must be between 0 and 1")
    if not 0 <= min_cool <= 1:
        raise ValueError("Minimum cool duty must be between 0 and 1")
    # Off/invalid measurements still produce zero. Do not exceed the total.
    requested_cool = total * (1.0 - warm_ratio)
    cool = (max(requested_cool, min(total, min_cool)) if requested_cool > 0 else 0.0)
    return total - cool, cool


def estimate_color_temperature(red, green, blue, clear, integration_ms):
    """Approximate incident-light CCT in kelvin using the DN40 B/R ratio.

    Reference: Adafruit's TCS34725 _temperature_and_lux_dn40 implementation.
    Very dark (C<10), saturated, or unusable corrected channels yield None.
    This is an estimate of sensed light, not the LED's configured color mix.
    """
    saturation = min(65535, round(integration_ms / 2.4) * 1024)
    if integration_ms < 150:
        saturation *= 0.75  # margin for light-source ripple, per DN40
    if clear < 10 or max(red, green, blue, clear) >= saturation:
        return None
    infrared = max(0.0, (red + green + blue - clear) / 2.0)
    corrected_red, corrected_blue = red - infrared, blue - infrared
    if corrected_red <= 0 or corrected_blue <= 0:
        return None
    return 3810.0 * corrected_blue / corrected_red + 1391.0


def estimate_lux(red, green, blue, clear, integration_ms, gain,
                 factor=1.0, offset=0.0):
    """DN40-style illuminance estimate; factor/offset require a reference meter.

    Returns None for saturation. Zero light remains valid for feedback control.
    Reference coefficients: Adafruit TCS34725 _temperature_and_lux_dn40.
    """
    saturation = min(65535, round(integration_ms / 2.4) * 1024)
    if integration_ms < 150:
        saturation *= 0.75
    if max(red, green, blue, clear) >= saturation:
        return None
    infrared = max(0.0, (red + green + blue - clear) / 2.0)
    r, g, b = red - infrared, green - infrared, blue - infrared
    uncalibrated = max(0.0, (0.136 * r + g - 0.444 * b) * 310.0
                       / (integration_ms * gain))
    return max(0.0, uncalibrated * factor + offset)


def preset_lcd_readings(temperature, measured_lux, preset):
    valid_k = (temperature is not None and math.isfinite(temperature)
               and 0 < temperature <= 99999)
    kelvin = f"{temperature:.0f}" if valid_k else "N/A"
    first = f"CCT:{kelvin} K".ljust(16)
    if measured_lux is None or not math.isfinite(measured_lux) or measured_lux < 0:
        reading = "N/A"
    elif round(measured_lux) > 9999:
        reading = "HIGH"
    else:
        reading = str(round(measured_lux))
    second = f"E:{reading} lx".ljust(15) + str(LIGHTING_PRESETS[preset]["number"])
    return first, second


def lcd_readings(temperature, duty, monitor=False):
    # Both rows fit 16 characters, including their units, even at 100% duty.
    valid = (temperature is not None and math.isfinite(temperature)
             and 0 < temperature <= 99999)
    first = f"ColorTemp:{temperature:5.0f}K" if valid else "ColorTemp: N/A K"
    label = "EstBright" if monitor else "Brightness"
    second = f"{label}:{duty * 100:3.0f}%"
    return first, second


def stop_handler(signum, frame):
    raise KeyboardInterrupt


def test_led_channel(channel, duty=1.0, frequency=500):
    """Run one channel at a fixed PWM duty for five seconds; no feedback."""
    from gpiozero import PWMOutputDevice

    with ExitStack() as stack:
        outputs = {}
        for name, pin in (("warm", 18), ("cool", 19)):
            output = PWMOutputDevice(pin, active_high=True, initial_value=0,
                                     frequency=frequency)
            stack.callback(output.close)
            stack.callback(output.off)
            outputs[name] = output
        outputs[channel].value = duty
        pin = 18 if channel == "warm" else 19
        print(f"單路測試：{channel}，GPIO{pin} 固定 PWM {duty:.0%}、{frequency} Hz，持續 5 秒；另一路關閉。"
              "結束後兩路都關閉，Ctrl+C 可提前停止。", flush=True)
        time.sleep(5)
    print("單路測試結束，已關閉兩路輸出。", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--control", choices=("lux", "clear"), default="lux",
                        help="Lux feedback (default), or legacy Clear mapping")
    parser.add_argument("--preset", choices=tuple(LIGHTING_PRESETS), default="study")
    parser.add_argument("--target-k", type=int, default=None,
                        help="Custom CCT target 2500..6500 K; retain preset's lux")
    parser.add_argument("--no-keyboard", action="store_true")
    parser.add_argument("--ble", action="store_true",
                        help="Enable SmartLamp BLE peripheral for phone control")
    parser.add_argument("--web", action="store_true",
                        help="Enable local Wi-Fi phone UI (same network)")
    parser.add_argument("--web-port", type=int, default=8080)
    parser.add_argument("--cct-gain", type=float, default=0.00002)
    parser.add_argument("--cct-tolerance", type=float, default=150,
                        help="CCT deadband in K; 0 (default) continuously corrects error")
    parser.add_argument("--cct-control", choices=("fixed", "feedback"), default="fixed",
                        help="Fixed preset mixes (default), or estimated CCT feedback")
    parser.add_argument("--mode-input", choices=("touch-high", "touch-low", "button"),
                        default="touch-high",
                        help="GPIO5 input: high-active TTP223 (default), low-active touch, or button")
    parser.add_argument("--double-tap-window", type=float, default=0.6,
                        help="Seconds from first release to second press")
    parser.add_argument("--touch-debounce", type=float, default=0.03,
                        help="Required stable HIGH time, seconds")
    parser.add_argument("--touch-release-debounce", type=float, default=0.12,
                        help="Required stable LOW time before accepting release, seconds")
    parser.add_argument("--touch-debug", action="store_true",
                        help="Print raw touch press/release edges for diagnosis")
    parser.add_argument("--no-button", "--no-mode-input", action="store_true",
                        help="Disable GPIO5 mode input")
    parser.add_argument("--lux-factor", type=float, default=1.0)
    parser.add_argument("--lux-offset", type=float, default=0.0)
    parser.add_argument("--lux-gain", type=float, default=0.0002,
                        help="Feedback gain in duty / lux / second")
    parser.add_argument("--lux-tolerance", type=float, default=20.0)
    parser.add_argument("--study-warm-ratio", type=float, default=0.5)
    parser.add_argument("--work-warm-ratio", type=float, default=0.0)
    parser.add_argument("--reading-warm-ratio", type=float, default=1.0)
    parser.add_argument("--mode", choices=("monitor", "single", "cct"),
                        default="cct")
    parser.add_argument("--dark-count", type=int, default=20)
    parser.add_argument("--bright-count", type=int, default=600)
    parser.add_argument("--max-duty", type=float, default=1.0,
                        help="Initial test cap; not LED current limiting")
    parser.add_argument("--min-duty", type=float, default=0.05,
                        help="Minimum normal total duty; q/errors still switch off")
    parser.add_argument("--min-cool-duty", type=float, default=0.02,
                        help="Minimum nonzero cool PWM in cct mode; zero remains off")
    parser.add_argument("--warm-ratio", type=float, default=0.5,
                        help="CCT duty fraction, 0=cool, 1=warm")
    parser.add_argument("--pwm-hz", type=int, default=500)
    parser.add_argument("--gain", type=int, choices=(1, 4, 16, 60), default=1)
    parser.add_argument("--integration-ms", type=float, default=50)
    parser.add_argument("--count", type=int, default=0,
                        help="Readings before stopping; 0=until Ctrl+C")
    parser.add_argument("--log-interval", type=float, default=2.0,
                        help="Seconds between status logs; does not slow dimming")
    parser.add_argument("--control-interval", type=float, default=0.1,
                        help="Target control period in seconds (default 0.1)")
    parser.add_argument("--lcd", action="store_true", default=True,
                        help="Enable the SDEC parallel 16x2 LCD (default)")
    parser.add_argument("--no-lcd", action="store_false", dest="lcd",
                        help="Disable the LCD and free its GPIO pins")
    parser.add_argument("--lcd-test", action="store_true",
                        help="Test only LCD; no sensor or PWM, Ctrl+C to stop")
    parser.add_argument("--channel-test", choices=("warm", "cool"), default=None,
                        help="Test one channel at max-duty PWM for 5 seconds")
    args = parser.parse_args(argv)
    if not 0 <= args.dark_count < args.bright_count <= 65535:
        parser.error("Need 0 <= dark-count < bright-count <= 65535")
    if not 0 < args.max_duty <= 1 or not 0 <= args.warm_ratio <= 1:
        parser.error("Need 0 < max-duty <= 1 and 0 <= warm-ratio <= 1")
    if not 0 <= args.min_duty <= args.max_duty:
        parser.error("Need 0 <= min-duty <= max-duty")
    if not math.isfinite(args.min_cool_duty) or not 0 <= args.min_cool_duty <= 1:
        parser.error("min-cool-duty must be finite and 0..1")
    if args.mode == "cct" and args.channel_test is None and not args.lcd_test:
        if args.min_cool_duty > args.max_duty:
            parser.error("min-cool-duty cannot exceed max-duty")
        args.min_duty = max(args.min_duty, args.min_cool_duty)
    if not math.isfinite(args.double_tap_window) or not 0.1 < args.double_tap_window <= 2:
        parser.error("double-tap-window must be > 0.1 and <= 2 seconds")
    if not math.isfinite(args.touch_debounce) or not 0.005 <= args.touch_debounce <= 0.2:
        parser.error("touch-debounce must be 0.005..0.2 seconds")
    if (not math.isfinite(args.touch_release_debounce)
            or not 0.03 <= args.touch_release_debounce <= 0.5):
        parser.error("touch-release-debounce must be 0.03..0.5 seconds")
    if not 1 <= args.pwm_hz <= 2000:
        parser.error("pwm-hz must be 1..2000; check module response separately")
    if not math.isfinite(args.integration_ms) or not 2.4 <= args.integration_ms <= 614.4:
        parser.error("integration-ms must be 2.4..614.4")
    if args.count < 0:
        parser.error("count must be >= 0")
    if not math.isfinite(args.log_interval) or args.log_interval <= 0:
        parser.error("log-interval must be a positive finite number")
    if not math.isfinite(args.control_interval) or not 0.05 <= args.control_interval <= 5:
        parser.error("control-interval must be 0.05..5 seconds")
    for name in ("lux_factor", "lux_gain", "cct_gain"):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            parser.error(f"{name.replace('_', '-')} must be positive and finite")
    if not math.isfinite(args.lux_offset):
        parser.error("lux-offset must be finite")
    if not math.isfinite(args.lux_tolerance) or args.lux_tolerance < 0:
        parser.error("lux-tolerance must be finite and >= 0")
    if not math.isfinite(args.cct_tolerance) or args.cct_tolerance < 0:
        parser.error("cct-tolerance must be finite and >= 0")
    if args.target_k is not None and not 2500 <= args.target_k <= 6500:
        parser.error("target-k must be 2500..6500")
    if not all(0 <= ratio <= 1 for ratio in
               (args.study_warm_ratio, args.work_warm_ratio, args.reading_warm_ratio)):
        parser.error("preset warm ratios must be 0..1")
    if args.control == "lux" and args.mode == "single":
        parser.error("Lux presets require cct or monitor mode; single cannot mix colors")
    if args.ble and args.control != "lux":
        parser.error("BLE control requires --control lux")
    if args.web and (args.control != "lux" or args.mode == "monitor"):
        parser.error("Web lamp control requires --control lux --mode cct")
    if not 1 <= args.web_port <= 65535:
        parser.error("web-port must be 1..65535")

    signal.signal(signal.SIGTERM, stop_handler)
    try:
        if args.channel_test is not None:
            test_led_channel(args.channel_test, args.max_duty, args.pwm_hz)
            return 0
        if args.lcd_test:
            with ExitStack() as stack:
                lcd = LCD16x2()
                stack.callback(lcd.close)
                lcd.show("LCD 16x2 OK", "Ctrl+C to exit")
                print("LCD 測試中，未啟用感測器或 PWM。按 Ctrl+C 結束。", flush=True)
                while True:
                    time.sleep(1)

        # Imports are local so --help and algorithm tests work without hardware.
        from smbus import SMBus

        with ExitStack() as stack:
            bus = SMBus(1)
            stack.callback(bus.close)
            sensor_id = bus.read_byte_data(ADDRESS, 0x92)
            if sensor_id not in (0x44, 0x4D, 0x10):
                raise RuntimeError(f"不支援的感測器 ID：0x{sensor_id:02X}")
            stack.callback(bus.write_byte_data, ADDRESS, 0x80, 0)
            cycles = max(1, min(256, int(args.integration_ms / 2.4)))
            actual_ms = cycles * 2.4
            bus.write_byte_data(ADDRESS, 0x80, 0)
            bus.write_byte_data(ADDRESS, 0x81, (256 - cycles) & 0xFF)
            bus.write_byte_data(ADDRESS, 0x8F, (1, 4, 16, 60).index(args.gain))
            bus.write_byte_data(ADDRESS, 0x80, 1)
            time.sleep(0.003)
            bus.write_byte_data(ADDRESS, 0x80, 3)
            saturation = min(65535, cycles * 1024)

            lcd = None
            if args.lcd:
                lcd = LCD16x2()
                stack.callback(lcd.close)
                lcd.show("Smart Lamp", "Starting...")

            outputs = []
            if args.mode != "monitor":
                from gpiozero import PWMOutputDevice
                for pin in ((18, 19) if args.mode == "cct" else (18,)):
                    output = PWMOutputDevice(pin, active_high=True,
                                             initial_value=0,
                                             frequency=args.pwm_hz)
                    # LIFO: command OFF before releasing GPIO.
                    stack.callback(output.close)
                    stack.callback(output.off)
                    outputs.append(output)

            presses = SimpleQueue()
            web = None
            if args.web:
                from smart_lamp_web import WebControl
                web = WebControl(presses, port=args.web_port)
                stack.callback(web.close)
                print(f"手機介面：http://raspberrypiforlight.local:{args.web_port}；"
                      "請讓手機與樹莓派連到同一區域網路。", flush=True)
            ble = None
            if args.ble:
                from smart_lamp_ble import BLEControl
                ble = BLEControl(presses)
                stack.callback(ble.close)
                print("BLE 啟動中，等候『BLE 已就緒』後再從手機連線。", flush=True)
            gestures = TouchGestures(args.double_tap_window, args.touch_debounce,
                                     release_debounce=args.touch_release_debounce)
            if args.control == "lux" and not args.no_button:
                from gpiozero import Button
                # TTP223 OUT goes high on touch; pull-down makes high the active level.
                # Low-active touch modules and mechanical buttons use a pull-up.
                button = Button(5, pull_up=(args.mode_input != "touch-high"), bounce_time=None)
                stack.callback(button.close)
                stack.callback(setattr, button, "when_pressed", None)
                stack.callback(setattr, button, "when_released", None)
                gestures = TouchGestures(args.double_tap_window, args.touch_debounce,
                                         initial_active=button.is_pressed,
                                         release_debounce=args.touch_release_debounce)
                # Queue both raw levels; stable-time debounce happens on main thread.
                button.when_pressed = lambda: presses.put(("touch-edge", (True, time.monotonic())))
                button.when_released = lambda: presses.put(("touch-edge", (False, time.monotonic())))

            preset = args.preset
            lamp_on = True
            ratios = {"study": args.study_warm_ratio, "work": args.work_warm_ratio,
                      "reading": args.reading_warm_ratio}
            mix = ratios[preset] if args.control == "lux" else args.warm_ratio
            controller = LuxController(args.max_duty, args.lux_gain, args.lux_tolerance,
                                       minimum=args.min_duty)
            color_controller = ColorController(mix, args.cct_gain, args.cct_tolerance)
            custom_k = args.target_k
            if custom_k is not None and args.cct_control == "feedback":
                color_controller.retarget(min(1.0, (6500 - custom_k) / 3500))
            keyboard = KeyboardInput(enabled=not args.no_keyboard and args.control == "lux")
            filtered_k = None
            filtered_lux = None
            previous_control = None
            filtered = None
            duty = 0.0
            interval = max(args.control_interval, actual_ms / 1000 + 0.01)
            print(f"模式={args.mode}；增益={args.gain}x；積分時間={actual_ms:.1f}ms")
            print(f"控制目標週期={interval:.3f} 秒；log 間隔={args.log_interval:.1f} 秒。")
            if args.control == "lux":
                info = LIGHTING_PRESETS[preset]
                print(f"自動補光：{info['label']}，目標={info['target_lux']:.0f} lx，"
                      f"色溫目標={custom_k or info['target_k']} K；"
                      f"容許誤差=±{args.lux_tolerance:.0f} lx；"
                      f"總占空比範圍={args.min_duty:.0%}–{args.max_duty:.0%}")
                print("照度為 TCS34725 估算值，請用照度計校正 factor/offset；"
                      "感測器需量到桌面環境光＋檯燈光。")
                print("冷暖控制：" + ("固定混光比例，K 為未校正的預期設定。"
                      if args.cct_control == "fixed" else "感測估計色溫回授（需校正）。"))
                if args.cct_control == "feedback":
                    print("色溫誤差 ≥500 K：快速修正；誤差 <500 K：慢速微調。")
                if not args.no_button:
                    if args.mode_input == "button":
                        print("按鈕：GPIO5（Pin29）經按鈕接 GND（Pin30）。")
                    else:
                        level = "高" if args.mode_input == "touch-high" else "低"
                        print(f"觸控：VCC→Pin17（3.3V）、GND→Pin30、OUT→Pin29（GPIO5），"
                              f"{level}電位有效，使用瞬時模式。")
                    print(f"放開後單點開／關燈，雙點切換 1→2→3→1；"
                          f"第一次放開到第二次觸摸需在 {args.double_tap_window:.2f} 秒內，"
                          f"按下消抖={args.touch_debounce:.3f} 秒，"
                          f"放開須穩定 {max(args.touch_debounce, args.touch_release_debounce):.3f} 秒。")
                if keyboard.fd is not None:
                    print("鍵盤控制已啟用：請在目前這個終端機輸入，再按 Enter。", flush=True)
                    print(KEYBOARD_HELP, flush=True)
                elif not args.no_keyboard:
                    print("目前沒有可讀取的互動終端機；鍵盤控制未啟用，按鈕與命令列設定仍可用。")
            else:
                print(f"Clear 門檻：暗={args.dark_count}，亮={args.bright_count}；"
                      f"總占空比範圍={args.min_duty:.0%}–{args.max_duty:.0%}")
            print("Ctrl+C 關燈結束。")
            if args.mode != "monitor":
                print("GPIO18（實體 Pin12）=第一路；GPIO19（實體 Pin35）=第二路。")
                if args.mode == "cct":
                    print(f"冷光可關閉，非零輸出最低 {args.min_cool_duty:.1%}，包含在總占空比內；"
                          "關燈或感測無效時仍歸零。")
            time.sleep(actual_ms / 1000 + 0.01)
            number = 0
            last_log = None
            while args.count == 0 or number < args.count:
                loop_started = time.monotonic()
                if ble is not None:
                    ble.poll()
                for line in keyboard.poll():
                    print(f"收到鍵盤輸入：{line!r}", flush=True)
                    try:
                        command = parse_keyboard_command(line)
                        if command is not None:
                            presses.put(command)
                    except ValueError as exc:
                        print(f"輸入未採用：{exc}", flush=True)
                actions = []
                while True:
                    try:
                        action, value = presses.get_nowait()
                    except Empty:
                        break
                    if action == "touch-edge":
                        active, stamp = value
                        if args.touch_debug:
                            print(f"觸控原始：{'按下' if active else '放開'} t={stamp:.3f}", flush=True)
                        actions.extend((gesture, None) for gesture in gestures.edge(active, stamp))
                    else:
                        actions.append((action, value))
                actions.extend((gesture, None) for gesture in gestures.flush(time.monotonic()))
                for action, value in actions:
                    remote_source = "BLE"
                    if action == "web-command":
                        action, value = value
                        remote_source = "網頁"
                    if action == "quit":
                        print("鍵盤要求結束，關閉輸出並釋放 GPIO。", flush=True)
                        return 0
                    if action == "help":
                        print(KEYBOARD_HELP, flush=True)
                        continue
                    if action == "status":
                        last_log = None
                        continue
                    if action in ("toggle", "power"):
                        requested_on = not lamp_on if action == "toggle" else bool(value)
                        if requested_on == lamp_on:
                            continue
                        lamp_on = requested_on
                        controller.duty = 0.0
                        duty = 0.0
                        if not lamp_on:
                            for output in outputs:
                                output.off()
                        source = "觸控單點：" if action == "toggle" else remote_source + "："
                        print(source + ("開燈，恢復目前模式。" if lamp_on
                                              else "關燈，保留目前模式；觸控仍可使用。"), flush=True)
                        last_log = None
                        continue
                    old_setting = (preset, custom_k)
                    if action == "temperature":
                        custom_k = value
                    else:
                        if action == "next":
                            print("觸控雙點：切換模式。", flush=True)
                        elif action == "cycle":
                            print(remote_source + "：切換下一個模式。", flush=True)
                        preset = next_preset(preset) if action in ("next", "cycle") else value
                        custom_k = None
                    info = LIGHTING_PRESETS[preset]
                    if ((preset, custom_k) != old_setting and args.control == "lux"
                            and args.cct_control == "feedback"):
                        initial_mix = (min(1.0, (6500 - custom_k) / 3500) if custom_k is not None
                                       else ratios[preset])
                        color_controller.retarget(initial_mix)
                        filtered_k = None
                    print(f"設定：{info['label']}，目標 {info['target_lux']:.0f} lx，"
                          f"色溫目標 {custom_k or info['target_k']} K。", flush=True)
                    last_log = None
                red, green, blue, clear = read_raw(bus)
                temperature = estimate_color_temperature(red, green, blue, clear, actual_ms)
                filtered = clear if filtered is None else 0.4 * clear + 0.6 * filtered
                measured_lux = None
                control_now = time.monotonic()
                if args.control == "lux":
                    measured_lux = estimate_lux(red, green, blue, clear, actual_ms,
                                               args.gain, args.lux_factor, args.lux_offset)
                    if measured_lux is None:
                        filtered_lux = None
                    else:
                        filtered_lux = (measured_lux if filtered_lux is None
                                        else 0.2 * measured_lux + 0.8 * filtered_lux)
                    dt = interval if previous_control is None else control_now - previous_control
                    duty = (controller.update(filtered_lux, LIGHTING_PRESETS[preset]["target_lux"], dt)
                            if lamp_on else 0.0)
                    filtered_k = (temperature if filtered_k is None or temperature is None
                                  else 0.2 * temperature + 0.8 * filtered_k)
                    target_k = custom_k or LIGHTING_PRESETS[preset]["target_k"]
                    # Uncalibrated endpoint guess; targets below 3000 K start all-warm.
                    fallback = min(1.0, (6500 - target_k) / 3500) if custom_k else ratios[preset]
                    if args.cct_control == "feedback":
                        mix = color_controller.update(filtered_k, target_k, dt, fallback,
                                                      active=duty >= 0.02)
                    else:
                        mix = approach(mix, fallback)
                else:
                    target = max(args.min_duty, desired_duty(
                        filtered, args.dark_count, args.bright_count, args.max_duty))
                    duty = max(args.min_duty, approach(duty, target)) if lamp_on else 0.0
                previous_control = control_now
                cool_floor = args.min_cool_duty if args.mode == "cct" else 0.0
                warm, cool = channel_duties(duty, mix, min_cool=cool_floor)
                if args.mode == "single":
                    outputs[0].value = duty
                elif args.mode == "cct":
                    outputs[0].value = warm
                    outputs[1].value = cool
                warning = " 飽和：減少光線或降低增益／積分時間" if max(
                    red, green, blue, clear) >= saturation else ""
                if lamp_on and 0 < duty * (1 - mix) < cool_floor - 1e-9:
                    warning += f" 冷光已達最低 {cool_floor:.1%}，冷暖分配受限"
                lux_status = ""
                if args.control == "lux":
                    goal = LIGHTING_PRESETS[preset]["target_lux"]
                    reading = "N/A" if measured_lux is None else f"{measured_lux:.1f}"
                    lux_status = f" {LIGHTING_PRESETS[preset]['label']} 估計={reading} lx 目標={goal:.0f} lx"
                    sensed_k = "N/A" if temperature is None else f"{temperature:.0f}"
                    lux_status += f" 色溫估計={sensed_k} K 目標={target_k} K"
                    smooth_lux = "N/A" if filtered_lux is None else f"{filtered_lux:.1f}"
                    smooth_k = "N/A" if filtered_k is None else f"{filtered_k:.0f}"
                    lux_status += f" 平滑照度={smooth_lux} lx 平滑色溫={smooth_k} K"
                    if not lamp_on:
                        warning += " 電源關閉，保留模式設定"
                    elif measured_lux is None:
                        warning += " 照度估算無效，輸出歸零"
                    elif duty >= args.max_duty - 1e-9 and filtered_lux < goal - args.lux_tolerance:
                        warning += " 已達 PWM 上限，尚未到目標照度"
                    elif duty <= args.min_duty + 1e-9 and filtered_lux > goal + args.lux_tolerance:
                        warning += (" 已達最低亮度，照度仍高於目標" if args.min_duty > 0
                                    else " 燈已關閉，環境光仍高於目標")
                    if (args.cct_control == "feedback" and filtered_k is not None and duty >= 0.02
                            and ((mix >= 1 and filtered_k > target_k + args.cct_tolerance)
                                 or (mix <= 0 and filtered_k < target_k - args.cct_tolerance))):
                        warning += " 已達冷暖通道界限，色溫仍未到目標"
                label = "建議總占空比" if args.mode == "monitor" else "總占空比"
                channels = (f" 暖={warm:.1%} 冷={cool:.1%}" if args.mode == "cct"
                            else "")
                now = time.monotonic()
                if web is not None:
                    web.update_status(power=lamp_on, mode=LIGHTING_PRESETS[preset]["number"],
                                      target_lux=goal, target_k=target_k,
                                      custom_k=custom_k is not None,
                                      lux=measured_lux, cct=temperature,
                                      duty=duty, warning=warning.strip())
                if ble is not None:
                    lux_text = "N/A" if measured_lux is None else f"{measured_lux:.0f}"
                    k_text = "N/A" if temperature is None else f"{temperature:.0f}"
                    ble.update_status(
                        f"power={'on' if lamp_on else 'off'} mode={LIGHTING_PRESETS[preset]['number']} "
                        f"lux={lux_text} target_lux={goal:.0f} "
                        f"cct={k_text} target_k={target_k} pwm={duty:.0%}")
                if last_log is None or now - last_log >= args.log_interval:
                    if lcd is not None:
                        lines = (("Lamp OFF", f"Mode:{LIGHTING_PRESETS[preset]['number']} "
                                  f"{LIGHTING_PRESETS[preset]['label']}") if not lamp_on else
                                 preset_lcd_readings(temperature, measured_lux, preset)
                                 if args.control == "lux" else
                                 lcd_readings(temperature, duty, args.mode == "monitor"))
                        lcd.show(*lines)
                    print(f"R={red:5d} G={green:5d} B={blue:5d} C={clear:5d} "
                          f"平滑C={filtered:7.1f}{lux_status} {label}={duty:5.1%}{channels}{warning}",
                          flush=True)
                    last_log = now
                number += 1
                if args.count == 0 or number < args.count:
                    remaining = interval - (time.monotonic() - loop_started)
                    if remaining > 0:
                        time.sleep(remaining)
    except KeyboardInterrupt:
        print("已停止，已建立的輸出已執行關閉與釋放。")
        return 0
    except ImportError as exc:
        print(f"缺少套件：{exc}\n請執行：sudo apt install -y python3-smbus "
              "python3-gpiozero python3-lgpio\nBLE 另需：sudo apt install -y bluez "
              "python3-dbus python3-gi\n並使用 /usr/bin/python3 執行程式。",
              file=sys.stderr)
        return 1
    except PermissionError as exc:
        print(f"權限不足：{exc}\n請確認使用者屬於 i2c 與 gpio 群組，變更後重新登入。",
              file=sys.stderr)
        return 1
    except FileNotFoundError as exc:
        print(f"找不到裝置：{exc}\n請確認 /dev/i2c-1 存在；在 raspi-config 啟用 I2C 後重開機。",
              file=sys.stderr)
        return 1
    except Exception as exc:
        print(f"發生錯誤，已嘗試關閉並釋放輸出：{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
