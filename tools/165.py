from canframe import CanFrame
import time
import can

can_interface = "can0"
bus = can.interface.Bus(channel=can_interface, bustype="socketcan")

def calc_checksum(frame_bytes):
    if len(frame_bytes) != 7:
        raise ValueError("Frame harus 7 byte (Byte0..Byte6) tanpa checksum).")
    return sum(frame_bytes) % 256

baseline = 0x7FC
req_torque = 0

def send_can_frame(can_id, payload):
    msg = can.Message(arbitration_id=can_id,
                      data=payload,
                      is_extended_id=False)

    try:
        bus.send(msg)
    except can.CanError:
        print(f"\nCAN send failed for ID {hex(can_id)}")

while True:
    for counter in range(0x0, 0x10):   # 0..15 (rolling nibble)
        cf = CanFrame()

        # --- flag ---
        cf.set_byte(0, 0x82)  # nibble0=0, nibble1=2

        # --- torsi (12 bit mulai nibble3) ---
        value = baseline + req_torque
        cf.set_nibble_field(nibble_index=3, n_nibbles=3, value=value, msb_first=True)

        # --- b3, b4, b5 ---
        cf.set_byte(3, 0x00)
        cf.set_byte(4, 0x40)
        cf.set_byte(5, 0x00)

        # --- b6: counter di nibble low ---
        cf.set_nibble(12, 0x0)
        cf.set_nibble(13, counter & 0xF)   # rolling 0..F

        # --- checksum ---
        frame7 = cf.to_bytes()[:7]
        b7 = calc_checksum(frame7)
        cf.set_byte(7, b7)

        print(f"Counter={counter:02X} Payload:", [format(b, '#04x') for b in cf.to_bytes()])

        payload = cf.to_bytes()

        send_can_frame(0x165, payload)

        time.sleep(0.01)