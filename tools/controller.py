#!/usr/bin/env python3

import threading
import queue
import time
import serial
import can
import time
from pynput import keyboard
from canframe import CanFrame
from rollingcounter2bit import RollingCounter2bit

import threading

# ---- Global ----
req_torque = 0
torsi165 = 0

# =====================
# Utility checksum
# =====================
def checksum_sum(data):
    return sum(data) & 0xFF

def calc_checksum(frame_bytes):
    if len(frame_bytes) != 7:
        raise ValueError("Frame harus 7 byte (Byte0..Byte6) tanpa checksum).")
    total = sum(frame_bytes)
    return total % 256


# =====================
# Shared State
# =====================
class SharedState:
    def __init__(self):
        # flags
        self.running = True
        self.ignition = False
        self.ready = False
        self.ready_use = False
        self.brake = False
        self.bms_state = False

        # pedal sensors / commands
        self.pedal_pct1 = 0
        self.pedal_pct2 = 0
        self.pedal = 0            # filtered actual

        # gearbox
        self.gears = ["P", "R", "N", "D"]
        self.gear_index = 0
        self.gear_hex = [0x6, 0x4, 0x0, 0x2]  # mapping

        # inverter feedback
        self.inverter_flag = 0
        self.rpm = 0
        self.power = 0
        self.udc = 0
        self.idc = 0
        self.raw_rpm = 0

        # misc
        self.req_torque_155 = 0
        self.req_torque_165 = 0

        # locks
        self._lock = threading.Lock()

    # convenience getters/setters with lock
    def update_feedback(self, rpm=None, power=None, udc=None, raw_rpm=None, inverter_flag=None):
        with self._lock:
            if inverter_flag is not None:
                self.inverter_flag = inverter_flag
            if rpm is not None:
                self.rpm = rpm
            if power is not None:
                self.power = power
            if udc is not None:
                self.udc = udc
            if udc is not None and power is not None:
                idc = int((power * 1000) / udc)
                self.idc = idc
            if raw_rpm is not None:
                self.raw_rpm = raw_rpm

    def snapshot(self):
        with self._lock:
            return {
                "running": self.running,
                "ignition": self.ignition,
                "ready": self.ready,
                "ready_use": self.ready_use,
                "brake": self.brake,
                "bms_state": self.bms_state,
                "pedal_pct1": self.pedal_pct1,
                "pedal_pct2": self.pedal_pct2,
                "pedal": self.pedal,
                "gears": self.gears,
                "gear_index": self.gear_index,
                "gear_hex": self.gear_hex[self.gear_index],
                "inverter_flag": self.inverter_flag,
                "rpm": self.rpm,
                "power": self.power,
                "udc": self.udc,
                "idc": self.idc,
                "raw_rpm": self.raw_rpm,
                "req_torque_155": self.req_torque_155,
                "req_torque_165": self.req_torque_165,
            }

# =====================
# Pedal Sensor Reader (Serial) - runs in background thread
# =====================
class PedalSensorReader(threading.Thread):
    """
    Baca serial non-blocking dengan timeout=0, push data ke queue.
    Format serial: "pct1,pct2,pedalFilt\n"
    """

    def __init__(self, port="/dev/ttyUSB0", baud=115200, queue_max=200):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.q = queue.Queue(maxsize=queue_max)
        # timeout=0 -> non-blocking readline; we'll loop with small sleep
        self.ser = serial.Serial(port=self.port, baudrate=self.baud, timeout=0)
        # flush existing buffer
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            try:
                raw = self.ser.readline().decode("utf-8", errors="ignore").strip()
                if raw:
                    # permissive parsing
                    parts = raw.split(",")
                    if len(parts) >= 3:
                        try:
                            pct1 = float(parts[0])
                            pct2 = float(parts[1])
                            filt = float(parts[2])
                            item = (int(pct1), int(pct2), int(filt))
                            # always keep latest N by using put_nowait and dropping oldest if full
                            try:
                                self.q.put_nowait(item)
                            except queue.Full:
                                try:
                                    _ = self.q.get_nowait()
                                except queue.Empty:
                                    pass
                                try:
                                    self.q.put_nowait(item)
                                except queue.Full:
                                    pass
                        except ValueError:
                            # malformed numbers -> ignore
                            pass
            except Exception:
                # serial error -> brief sleep to avoid busy loop
                time.sleep(0.01)
            time.sleep(0.002)  # tiny sleep to yield

    def get_latest(self, default=(0,0,0)):
        """Ambil item paling terbaru di queue; jika tidak ada, kembalikan default."""
        last = default
        try:
            while True:
                last = self.q.get_nowait()
        except queue.Empty:
            pass
        return last

    def stop(self):
        self._stop.set()
        try:
            self.ser.close()
        except Exception:
            pass

# =====================
# CAN Receiver thread (updates shared state immediately)
# =====================
class CanReceiver(threading.Thread):
    """
    Dedicated CAN receiver to avoid blocking main loop.
    Parses 0x16C (rpm/power) and 0x16E (udc) plus forwards raw to callbacks.
    """

    def __init__(self, bus, state: SharedState, rx_callbacks=None):
        super().__init__(daemon=True)
        self.bus = bus
        self.state = state
        self.rx_callbacks = rx_callbacks or {}  # mapping can_id -> function(data_bytes)
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            try:
                msg = self.bus.recv(timeout=0.05)  # short timeout
                if msg is None:
                    continue
                can_id = msg.arbitration_id
                data = list(msg.data)
                # basic checksum check if needed: not mandatory for received frames here
                # parse 0x16C -> rpm/power
                if can_id == 0x16C:
                    # raw rpm: bytes 3 (hi) + 4 (lo) -> baseline 0x4000
                    raw_rpm = (data[3] << 8) | data[4]
                    rpm = raw_rpm - 0x4000
                    raw_kw = (data[5] << 8) | data[6]
                    kw_3nibble = raw_kw >> 4
                    power = kw_3nibble - 0x3FC
                    inverter_flag = data[0] & 0xFF
                    self.state.update_feedback(rpm=rpm, power=power, raw_rpm=raw_rpm, inverter_flag=inverter_flag)
                # parse 0x16E -> udc
                elif can_id == 0x16E:
                    raw_vbus = (data[4] << 8) | data[5]
                    vbus_3nibble = raw_vbus & 0x0FFF
                    self.state.update_feedback(udc=vbus_3nibble)
                # user callbacks
                if can_id in self.rx_callbacks:
                    try:
                        self.rx_callbacks[can_id](data)
                    except Exception as e:
                        print(f"RX callback error for {hex(can_id)}: {e}")
            except Exception as e:
                # don't crash thread on errors
                # print("CAN recv error:", e)
                time.sleep(0.01)

    def stop(self):
        self._stop.set()


# =====================
# CAN Frame Builders (155, 165, 36A) - stateless functions wrapped in class
# =====================
class CanBuilders:
    def __init__(self, state: SharedState):
        self.state = state
        # counters & baseline values
        self.counter_drive_index_b1 = 0
        self.counter_drive_value_b1_off = [0x00, 0x01, 0x02, 0x03]
        self.counter_drive_value_b1_on = [0x04, 0x05, 0x06, 0x07]
        self.counter_drive_value_b1_ready = [0x88, 0x89, 0x8A, 0x8B]
        self.counter_drive_value_b1_ready_use = [0x8C, 0x8D, 0x8E, 0x8F]
        self.send_b1_09 = False
        self.send_b1_09_called = False

        self.counter_165_nb13 = 0
        self.baseline_165_nb345 = 0x7FC

        self.rc36a = RollingCounter2bit(start=0)
        self.base_frame_36a = [0x00, 0x5A, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00]

    # helper untuk set counter drive b1
    def drive_counter_b1(self):
        s = self.state.snapshot()
        ignition = s["ignition"]
        ready = s["ready"]
        bms_state = s["bms_state"]
        ready_use = s["ready_use"]

        if not ignition:
            c_val = self.counter_drive_value_b1_off
        elif ignition and not ready and not bms_state:
            c_val = self.counter_drive_value_b1_on
        elif ignition and bms_state and not ready:
            c_val = self.counter_drive_value_b1_ready
            self.send_b1_09_called = True
        elif ignition and ready and bms_state and ready_use:
            c_val = self.counter_drive_value_b1_ready_use
        else:
            c_val = self.counter_drive_value_b1_ready

        val = c_val[self.counter_drive_index_b1]
        self.counter_drive_index_b1 = (self.counter_drive_index_b1 + 1) % len(c_val)

        if not self.send_b1_09_called:
            self.send_b1_09 = True
            self.send_b1_09_called = True

        if self.send_b1_09:
            out = 0x09
            self.send_b1_09 = False
        else:
            out = val
        return out

    def sending_155(self):
        """
        Build payload for CAN ID 0x155 (8 bytes) based on state.
        """
        s = self.state.snapshot()
        cf = CanFrame()

        # counter
        counter = self.drive_counter_b1()
        cf.set_nibble_field(nibble_index=0, n_nibbles=2, value=counter, msb_first=True)

        # Brake nibble
        b1 = 0x20 if s["brake"] else 0x00
        cf.set_nibble_field(nibble_index=2, n_nibbles=2, value=b1, msb_first=True)

        # Pedal scaling
        if not s["brake"] and s["gears"][s["gear_index"]] in ("D", "R"):
            pd_persen = int((s["pedal_pct1"] / 100) * 100)
            pd_persen2 = int((s["pedal_pct2"] / 100) * 100)
        else:
            pd_persen = 0
            pd_persen2 = 0
        cf.set_nibble_field(nibble_index=4, n_nibbles=2, value=pd_persen, msb_first=True)
        cf.set_nibble_field(nibble_index=10, n_nibbles=2, value=pd_persen2, msb_first=True)

        # Torque 12-bit (centered on 0x7FC baseline)
        # use req_torque_155 from state (float -> int)
        req = int(s.get("req_torque_155", 0) if isinstance(s.get("req_torque_155", 0), (int,float)) else 0)
        value = 0x7FC + req 
        cf.set_nibble_field(nibble_index=6, n_nibbles=3, value=value, msb_first=True)

        # gear nibble
        gear_hex = s["gear_hex"]
        cf.set_nibble(index=9, value=gear_hex & 0xF)

        # nb12,13 filler
        cf.set_nibble(12, 0xF)
        cf.set_nibble(13, 0xF)

        # checksum
        frame7 = cf.to_bytes()[:7]
        b7 = calc_checksum(frame7)
        cf.set_byte(7, b7)

        return cf.to_bytes()

    def new_sending_165(self):
        global reverse_lockout, req_torque, torsi165
        """
        Build payload for CAN ID 0x165 (8 bytes).
        """
        s = self.state.snapshot()
        cf = CanFrame()

        # status nb0 index logic:
        if not s["ignition"]:
            status_idx = 0
        elif s["ignition"] and not s["ready"]:
            status_idx = 1
        else:
            status_idx = 2
        status_nb0 = [0x2, 0x0, 0x8]
        nb0 = status_nb0[status_idx]

        cf.set_nibble(0, nb0)
        cf.set_nibble(1, 0x2)
        cf.set_nibble(2, 0x0)

        # torque 12-bit at nibble3 (use req_torque_165)
        BASE = 0x7FC
        req = int(s.get("req_torque_165", 0) if isinstance(s.get("req_torque_165", 0), (int,float)) else 0)
        req = max(0, min(req, 100))  # clamp to keep it safe

        gear = s["gears"][s["gear_index"]] if 0 <= s["gear_index"] < len(s["gears"]) else "N"
        rpm = self.state.rpm if isinstance(self.state.rpm, (int,float)) else 0

        if gear == "R":
            if rpm < -1500:  # motor sudah jalan mundur

                val = max(0, min(req, 15)) # clamp / If the motor is below -1500 rpm, a torque request of less than -52 will be responded to and the motor will rotate faster.
                value = BASE - (val * 4)  # more aggressive
                
            else:
                val = max(0, min(req, 13)) # clamp maximum -52, if more than -52 the motor will move forward
                value = BASE - (val * 4)  # more aggressive

                if rpm == 0 and req > 13:
                    value = BASE + 4 # slightly forward for the kickoff


            
                
        else:
            value = BASE + req

        torsi165 = value - BASE
        cf.set_nibble_field(nibble_index=3, n_nibbles=3, value=value, msb_first=True)

        speed16_raw = int(s["raw_rpm"])
        b4 = (speed16_raw >> 8) & 0xFF
        b5 = speed16_raw & 0xFF

        # b3,b4,b5 default values
        cf.set_byte(3, 0x00)
        cf.set_byte(4, b4)
        cf.set_byte(5, b5)

        # nb12 nibble
        cf.set_nibble(12, 0x0)

        # counter nibble low = rolling 0..15
        ct = self.counter_165_nb13 % 16
        self.counter_165_nb13 = (self.counter_165_nb13 + 1) % 16
        cf.set_nibble(13, ct)

        # checksum
        frame7 = cf.to_bytes()[:7]
        b7 = calc_checksum(frame7)
        cf.set_byte(7, b7)

        return cf.to_bytes()

    def sending_36A(self):
        """
        Build 36A frame as list of bytes
        """
        s = self.state.snapshot()
        frame = self.base_frame_36a.copy()
        cnt = self.rc36a.next()

        speed16_raw = int(s["raw_rpm"])
        delta = speed16_raw - 0x4000
        mirror = abs(delta)
        frame[2] = (mirror >> 8) & 0xFF
        frame[3] = mirror & 0xFF

        frame[4] = (speed16_raw >> 8) & 0xFF
        frame[5] = speed16_raw & 0xFF

        # insert rolling counter bit into frame[6]
        frame[6] = RollingCounter2bit.insert(frame[6], cnt)

        # checksum simple
        frame[7] = sum(frame[:7]) % 256

        # return bytes
        return bytes(frame)
    
    def sending_4C6(self):
        s = self.state.snapshot()
        frame = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

        gear = s["gears"][s["gear_index"]] if 0 <= s["gear_index"] < len(s["gears"]) else "N"

        if gear == "R":
            frame[3] = 0xC4     # 

        elif gear == "D":
            frame[3] = 0xC2

        else:
            frame[3] = 0xC0

        # return bytes
        return bytes(frame)


# =====================
# CAN Scheduler
# =====================
class CanScheduler(threading.Thread):
    """
    Runs as a background thread that periodically sends TX frames and triggers RX/watchdog callbacks.
    """
    def __init__(self, bus, schedule, state: SharedState):
        super().__init__(daemon=True)
        self.bus = bus
        self.schedule = schedule 
        self.next_send = {can_id: 0 for can_id in schedule}
        self._stop = threading.Event()
        self.state = state

    def run(self):
        while not self._stop.is_set():
            now = time.time()
            for can_id, cfg in list(self.schedule.items()):
                if now >= self.next_send.get(can_id, 0):
                    if cfg.get("enable", False):
                        try:
                            typ = cfg.get("type")
                            if typ == "tx":
                                payload = cfg["cmd"]()
                                if isinstance(payload, list):
                                    payload = bytes(payload)
                                msg = can.Message(arbitration_id=can_id, data=payload, is_extended_id=False)
                                try:
                                    self.bus.send(msg)
                                except can.CanError:
                                    print(f"CAN send failed for ID {hex(can_id)}")
                            elif typ == "rx":
                                # we won't block here; RX handled by CanReceiver thread
                                # but we can optionally poll one message quickly
                                msg = self.bus.recv(timeout=0)
                                if msg and msg.arbitration_id == can_id:
                                    cfg["cmd"](list(msg.data))
                            elif typ == "watchdog":
                                cfg["cmd"]()
                        except Exception as e:
                            print(f"Scheduler error for {hex(can_id)}: {e}")
                    self.next_send[can_id] = now + cfg.get("interval", 0.01)
            # sleep a small amount to avoid busy-loop
            time.sleep(0.002)

    def stop(self):
        self._stop.set()

# =====================
# Keyboard Handler (updates SharedState)
# =====================
class KeyboardHandler:
    def __init__(self, state: SharedState):
        self.state = state
        # use pynput listener but don't block main thread
        self.listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
        self._lock = threading.Lock()

    def start(self):
        self.listener.start()

    def stop(self):
        self.listener.stop()

    def _on_press(self, key):
        try:
            if hasattr(key, "char") and key.char is not None:
                c = key.char
                if c == "q":
                    with self.state._lock:
                        self.state.running = False
                elif c == "s":
                    with self.state._lock:
                        self.state.ignition = not self.state.ignition


                elif c == "z":
                    # brake pressed
                    with self.state._lock:
                        self.state.brake = True
                        self.state.pedal = 0
                        # reset torque request
                        self.state.req_torque_155 = 0
                        self.state.req_torque_165 = 0
                        if self.state.ignition and not self.state.bms_state:
                            self.state.bms_state = True
                # other char keys can be added here
        except Exception:
            pass

        # special keys
        try:
            if key == keyboard.Key.left:
                with self.state._lock:
                    self.state.ready_use = True
                    if self.state.brake:
                        self.state.gear_index = (self.state.gear_index - 1) % len(self.state.gears)
                        if self.state.gears[self.state.gear_index] not in ("D", "R"):
                            self.state.pedal = 0
            elif key == keyboard.Key.right:
                with self.state._lock:
                    self.state.ready_use = True
                    if self.state.brake:
                        self.state.gear_index = (self.state.gear_index + 1) % len(self.state.gears)
                        if self.state.gears[self.state.gear_index] not in ("D", "R"):
                            self.state.pedal = 0
        except Exception:
            pass

    def _on_release(self, key):
        try:
            if hasattr(key, "char") and key.char == "z":
                with self.state._lock:
                    self.state.brake = False
        except Exception:
            pass
        # allow ESC to stop listener if desired
        if key == keyboard.Key.esc:
            with self.state._lock:
                self.state.running = False

# =====================
# High-level App
# =====================
class ControllerApp:
    def __init__(self, can_interface="can0", serial_port="/dev/ttyUSB0"):
        self.state = SharedState()

        # CAN bus
        self.bus = can.interface.Bus(channel=can_interface, bustype="socketcan")

        # pedal reader
        self.pedal_reader = PedalSensorReader(port=serial_port)

        # can receiver
        self.can_receiver = CanReceiver(self.bus, self.state, rx_callbacks={
            # 0x16c: listening_16c 
        })

        # builders
        self.builders = CanBuilders(self.state)

        # schedule
        self.schedule = {
            0x155: {"enable": True, "type": "tx", "interval": 0.01, "cmd": self._send_155},
            0x165: {"enable": True, "type": "tx", "interval": 0.01, "cmd": self._send_165},
            0x36A: {"enable": True, "type": "tx", "interval": 0.01, "cmd": self._send_36A},
            0x4C6: {"enable": True, "type": "tx", "interval": 0.1,  "cmd": self._send_4C6},
            0x000: {"enable": True, "type": "watchdog", "interval": 0.1, "cmd": self._watchdog},
        }
        self.scheduler = CanScheduler(self.bus, self.schedule, self.state)

        # keyboard
        self.kb = KeyboardHandler(self.state)

    # wrappers for scheduler to call (they must return bytes for tx)
    def _send_155(self):
        return self.builders.sending_155()

    def _send_165(self):
        return self.builders.new_sending_165()

    def _send_36A(self):
        return self.builders.sending_36A()
    
    def _send_4C6(self):
        return self.builders.sending_4C6()

    def _watchdog(self):
        with self.state._lock:
            if not self.state.ignition:
                self.state.ready = False
                self.state.bms_state = False
            elif self.state.ignition and not self.state.ready:
                self.state.gear_index = 0

    def start(self):
        # start background threads
        self.pedal_reader.start()
        self.can_receiver.start()
        self.scheduler.start()
        self.kb.start()

        print("Controller started. Press 'q' to quit, 's' to toggle ignition.")

        last_off = None
        last_print = 0

        try:
            # main coordination loop: read pedal, update state, print
            while True:
                s = self.state.snapshot()
                if not s["running"]:
                    break

                # read latest pedal values (non-blocking)
                pct1, pct2, filt = self.pedal_reader.get_latest((s["pedal_pct1"], s["pedal_pct2"], s["pedal"]))
                with self.state._lock:
                    self.state.pedal_pct1 = pct1
                    self.state.pedal_pct2 = pct2
                    self.state.pedal = filt

                # print(f"\rPedal read: pct1={pct1} pct2={pct2} filt={filt}   ")

                with self.state._lock:
                    ready = self.state.ready
                    brake = self.state.brake
                    gear_ok = self.state.gears[self.state.gear_index] in ("D", "R")
                    udc = self.state.udc

                # update state inverter
                with self.state._lock:
                    if self.state.ignition:
                        if self.state.inverter_flag == 0x10:
                            self.state.ready = True
                        elif self.state.inverter_flag == 0x08:
                            self.state.ready = False

                # safety: if udc low, reset ready/bms/gear/pedal/torque
                if udc < 10:
                    with self.state._lock:
                        self.state.ready = False
                        self.state.bms_state = False
                        self.state.gear_index = 0
                        self.state.pedal = 0
                        self.state.req_torque_155 = 0
                        self.state.req_torque_165 = 0

                if ready and (not brake) and gear_ok:
                    with self.state._lock:
                        # assign to both request variables
                        self.state.req_torque_155 = int(self.state.pedal)
                        self.state.req_torque_165 = int(self.state.pedal)
                else:
                    # if not ready or braking, torque 0
                    with self.state._lock:
                        self.state.req_torque_155 = 0
                        self.state.req_torque_165 = 0

                # print status periodically (every 0.05s)
                now = time.time()
                if now - last_print >= 0.05:
                    snap = self.state.snapshot()
                    print(f"\rIgnition={snap['ignition']} | Ready={snap['ready']} Brake={snap['brake']} | "
                          f"Pedal={snap['pedal']} | Torsi155={int(snap.get('req_torque_155',0))} - Torsi165={int(snap.get('req_torque_165',0))} | "
                          f"RPM={int(snap['rpm'])} | Power={int(snap['power'])} | Udc={int(snap['udc'])} | Idc={int(snap['idc'])} |  "
                          f"req_torque={int(req_torque)} | Torsi165={int(torsi165)}    ",
                          end="", flush=True)
                    last_print = now

                # track last_off similar to original
                if not s["ignition"] and last_off is None:
                    last_off = now
                elif s["ignition"]:
                    last_off = None

                # small sleep - main loop lightweight now
                time.sleep(0.005)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def stop(self):
        print("\nStopping...")
        self.pedal_reader.stop()
        self.can_receiver.stop()
        self.scheduler.stop()
        self.kb.stop()
        # give threads a bit to exit
        time.sleep(0.05)
        print("Stopped.")

# =====================
# Entrypoint
# =====================
if __name__ == "__main__":
    app = ControllerApp(can_interface="can0", serial_port="/dev/ttyUSB0")
    app.start()
