import time
from machine import Pin, SPI
from .config import BOARD_SPI_SCK, BOARD_SPI_MISO, BOARD_SPI_MOSI, BOARD_SPI_CS


class ImuSensor:
    def __init__(self, sck=BOARD_SPI_SCK, miso=BOARD_SPI_MISO, mosi=BOARD_SPI_MOSI, cs_pin=BOARD_SPI_CS):
        self.sck = sck
        self.miso = miso
        self.mosi = mosi
        self.cs_pin = cs_pin
        self._cs = None
        self._spi = None
        self.ok = False
        self.who_am_i = 0

    def _write_reg(self, reg, val):
        self._cs.value(0)
        self._spi.write(bytearray([reg & 0x7F, val & 0xFF]))
        self._cs.value(1)

    def _read_reg(self, reg, length=1):
        self._cs.value(0)
        self._spi.write(bytearray([reg | 0x80]))
        data = self._spi.read(length)
        self._cs.value(1)
        return data

    def init(self):
        try:
            self._cs = Pin(self.cs_pin, Pin.OUT, value=1)
            self._spi = SPI(
                1,
                baudrate=1000000,
                polarity=0,
                phase=0,
                sck=Pin(self.sck),
                mosi=Pin(self.mosi),
                miso=Pin(self.miso),
            )
            self._write_reg(0x6B, 0x01)
            time.sleep_ms(20)
            who = self._read_reg(0x75, 1)[0]
            self.who_am_i = who
            if who in (0x70, 0x71, 0x73, 0x68):
                self._write_reg(0x1B, 0x18)
                self.ok = True
                return True
        except Exception:
            pass
        self.ok = False
        return False

    def read_gyro_rad(self):
        if not self.ok or not self._spi or not self._cs:
            return 0.0, 0.0, 0.0
        try:
            buf = self._read_reg(0x43, 6)
            vals = []
            for k in range(0, 6, 2):
                v = (buf[k] << 8) | buf[k + 1]
                if v & 0x8000:
                    v -= 65536
                vals.append((v / 16.384) * 0.01745329)
            return vals[0], vals[1], vals[2]
        except Exception:
            return 0.0, 0.0, 0.0