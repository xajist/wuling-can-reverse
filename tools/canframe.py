class CanFrame:
    def __init__(self, size_nibbles=16):
        self.frame = [0] * size_nibbles

    def set_nibble(self, index, value):
        if not 0 <= index < len(self.frame):
            raise IndexError("Nibble index harus valid")
        self.frame[index] = value & 0xF

    def get_nibble(self, index):
        if not 0 <= index < len(self.frame):
            raise IndexError("Nibble index harus valid")
        return self.frame[index] & 0xF

    def set_byte(self, byte_index, value):
        hi = (value >> 4) & 0xF
        lo = value & 0xF
        self.set_nibble(2 * byte_index, hi)
        self.set_nibble(2 * byte_index + 1, lo)

    def get_byte(self, byte_index):
        hi = self.get_nibble(2 * byte_index)
        lo = self.get_nibble(2 * byte_index + 1)
        return (hi << 4) | lo

    def to_bytes(self):
        out = []
        for i in range(0, len(self.frame), 2):
            out.append((self.frame[i] << 4) | self.frame[i+1])
        return out

    def from_bytes(self, byte_list):
        for i, b in enumerate(byte_list):
            self.set_byte(i, b)

    # ---------- NEW: nibble-aligned field helpers ----------
    def set_nibble_field(self, nibble_index, n_nibbles, value, msb_first=True):
        """
        Set field yang aligned per-nibble.
        - nibble_index : index nibble awal (0..15)
        - n_nibbles    : berapa nibble (misal 3 untuk 12-bit)
        - value        : nilai yang ingin ditaruh (0..(1<<(4*n_nibbles))-1)
        - msb_first    : True -> nibble_index gets MOST SIGNIFICANT nibble
                         False -> nibble_index gets LEAST SIGNIFICANT nibble
        """
        if not (0 <= nibble_index < len(self.frame)):
            raise IndexError("Nibble index out of range")
        if not (1 <= n_nibbles <= len(self.frame) - nibble_index):
            raise ValueError("n_nibbles out of range")

        if msb_first:
            # place MSB nibble into nibble_index, next into nibble_index+1, ...
            for j in range(n_nibbles):
                shift = 4 * (n_nibbles - 1 - j)
                nib = (value >> shift) & 0xF
                self.set_nibble(nibble_index + j, nib)
        else:
            # place LSB nibble into nibble_index, next into nibble_index+1, ...
            for j in range(n_nibbles):
                nib = (value >> (4 * j)) & 0xF
                self.set_nibble(nibble_index + j, nib)

    def get_nibble_field(self, nibble_index, n_nibbles, msb_first=True):
        """
        Read field yang aligned per-nibble; kembalikan integer.
        """
        if msb_first:
            value = 0
            for j in range(n_nibbles):
                nib = self.get_nibble(nibble_index + j)
                value = (value << 4) | (nib & 0xF)
            return value
        else:
            value = 0
            for j in range(n_nibbles):
                nib = self.get_nibble(nibble_index + j)
                value |= ( (nib & 0xF) << (4 * j) )
            return value
