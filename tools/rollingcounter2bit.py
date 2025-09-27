class RollingCounter2bit:
    def __init__(self, start=0):
        self.value = start & 0x03  # 0..3

    def next(self):
        """Ambil counter sekarang lalu increment (0→1→2→3→0)."""
        current = self.value
        self.value = (self.value + 1) & 0x03
        return current

    @staticmethod
    def extract(byte6):
        """Ambil 2-bit counter dari byte6 (bit7-6)."""
        return (byte6 >> 6) & 0x03

    @staticmethod
    def insert(byte6, counter_value):
        """Sisipkan counter (0..3) ke bit7-6 dari byte6."""
        byte6 = byte6 & 0x3F  # clear bit7-6
        byte6 |= (counter_value & 0x03) << 6
        return byte6