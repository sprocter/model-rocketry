"""A very simple driver for the ISM330DHCX Accelerometer and Gyroscope

--------------------------------------------------------------------------------
Copyright (C) 2026 Sam Procter

This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with this program.  If not, see <https://www.gnu.org/licenses/>.
--------------------------------------------------------------------------------
"""

from machine import SPI
from struct import unpack
import time

_REG_FIFO_CTRL3 = const(0x09)  # Datasheet pg 44
_REG_FIFO_CTRL4 = const(0x0A)  # Datasheet pg 45
_REG_WHO_AM_I = const(0x0F)  # Datasheet pg 48
_REG_CTRL1_XL = const(0x10)  # Datasheet pg 49
_REG_CTRL2_G = const(0x11)  # Datasheet pg 50
_REG_CTRL3_C = const(0x12)  # Datasheet pg 51
_REG_CTRL9_XL = const(0x18)  # Datasheet pg 58
_REG_OUT_TEMP_L = const(0x20)  # Datasheet pg 64
_REG_FIFO_STATUS1 = const(0x3A)  # Datasheet pg 70
_REG_FIFO_DATA_OUT = const(0x78)  # Datasheet pg 85

_EXPECTED_DEVICE_ID = const(0x6B)  # Datasheet pg 48

_G_TO_MS2 = const(9.80665)  # https://en.wikipedia.org/wiki/Standard_gravity
_TEMP_ADJUST = const(256)  # Datasheet page 13
_TEMP_OFFSET = const(25)  # Datasheet page 13
_GYRO_ADJUST = const(0.140)  # Datasheet pg 10
_ACCEL_ADJUST = const(0.000488 * _G_TO_MS2)  # Datasheet pg 10

_MAX_FIFO_SIZE = const(3 * 1_024)  # Datasheet pg 31


class ISM330DHCX:

    ADDR = const(0x6B)

    def __init__(self, cs: Pin, spi: SPI) -> None:
        self.spi = spi
        self.acc_x_err = 0.0
        self.acc_y_err = 0.0
        self.acc_z_err = 0.0
        self.gyro_x_err = 0.0
        self.gyro_y_err = 0.0
        self.gyro_z_err = 0.0
        self.cs = cs
        self.buffer = memoryview(bytearray(_MAX_FIFO_SIZE))
        self.buffer_count = 0  # Number of valid readings in the buffer

    def initialize(self, offsets: dict) -> None:
        self.read_reg(_REG_WHO_AM_I)[0]  # Ignore the first read, the line is dirty
        actual_device_id = int(self.read_reg(_REG_WHO_AM_I)[0])

        if actual_device_id != _EXPECTED_DEVICE_ID:
            raise OSError(
                f"ISM330DHCX has incorrect device id {actual_device_id}, expected {_EXPECTED_DEVICE_ID}"
            )

        # Reset the device using CTRL3_C
        # 0 0 0 0 0 0 0 1
        self.write_reg(_REG_CTRL3_C, 0x01)
        time.sleep_ms(100)  # Give the device time to do its reset

        # Enable "proper device configuration" 🤨 using CTRL9_XL
        # 1 1 1 0 0 0 1 0
        self.write_reg(_REG_CTRL9_XL, 0xe2)

        # Enable "Block Data Update" so we don't read partially-updated data
        # 0 0 0 0 0 1 0 0
        self.write_reg(_REG_CTRL3_C, 0x04)

        # Configure accelerometer using CTRL1_XL:
        #   1. ODR to 833Hz 0111
        #   2. Full-scale to 16g 01
        # 0 0
        self.write_reg(_REG_CTRL1_XL, 0x74)

        # Configure gyroscope using CTRL2_G:
        #   1. ODR to 833Hz 0111
        #   2. Fullscale to 4000dps 0001
        self.write_reg(_REG_CTRL2_G, 0x71)

        # Set Batch Data Rate (BDR) for gyro and accelerometer
        #   1. BDR to 833Hz for gyro 0111
        #   2. BDR to 833Hz for accelerometer 0111
        self.write_reg(_REG_FIFO_CTRL3, 0x77)

        # Set FIFO to overwrite old samples with new ones if it fills (which it shouldn't during normal operation)
        #   1. Don't batch timestamps in FIFO 00
        #   2. Don't batch temperature in FIFO 00
        #   3. 0
        #   4. Continuous FIFO mode (new overwrites old) 110
        self.write_reg(_REG_FIFO_CTRL4, 0x06)
        time.sleep_ms(100)  # Allow everything to wake up

        self.acc_x_err = offsets["ACC_X_ERR"]
        self.acc_y_err = offsets["ACC_Y_ERR"]
        self.acc_z_err = offsets["ACC_Z_ERR"]
        self.gyro_x_err = offsets["GYRO_X_ERR"]
        self.gyro_y_err = offsets["GYRO_Y_ERR"]
        self.gyro_z_err = offsets["GYRO_Z_ERR"]

    def write_reg(self, reg, val):
        self.cs.value(0)
        self.spi.write(bytearray([0x7F & reg, val]))
        self.cs.value(1)

    def read_reg(self, reg, length=1):
        self.cs.value(0)
        self.spi.write(bytearray([0x80 | reg]))
        data = self.spi.read(length)
        self.cs.value(1)
        return data

    def read_reg_into(self, reg, buf):
        self.cs.value(0)
        self.spi.write(bytearray([0x80 | reg]))
        self.spi.readinto(buf)
        self.cs.value(1)

    def read_raw(self) -> None:
        fifo_count_raw = self.read_reg(_REG_FIFO_STATUS1, 2)
        self.buffer_count = (fifo_count_raw[1] & 0x03) << 8 | fifo_count_raw[0]
        #print(self.buffer_count)
        self.read_reg_into(_REG_FIFO_DATA_OUT, self.buffer[: self.buffer_count * 7])

    @micropython.native
    def decode_fifo(self, count: int, reading: memoryview) -> tuple[
        tuple[float, float, float], # Averaged gyro reading
        tuple[float, float, float], # Averaged acc reading
        list[tuple[float, float, float]], # All gyro readings
        list[tuple[float, float, float]], # All acc readings
    ]:
        j = 0
        j7 = 0
        gyro_rdgs = 0
        acc_rdgs = 0
        half_count = (count // 2)
        g_xs = [0.0] * half_count
        g_ys = [0.0] * half_count
        g_zs = [0.0] * half_count
        h_a_xs = [0.0] * half_count
        h_a_ys = [0.0] * half_count
        h_a_zs = [0.0] * half_count
        while j < count:
            j7_1 = j7 + 7
            entry = reading[j7:j7_1]
            sensor = entry[0] >> 3
            if sensor == 1:  # Gyro
                unpacked_reading = unpack("<hhh", entry[1:7])
                g_xs[gyro_rdgs] = unpacked_reading[0] * _GYRO_ADJUST - self.gyro_x_err
                g_ys[gyro_rdgs] = unpacked_reading[1] * _GYRO_ADJUST - self.gyro_y_err
                g_zs[gyro_rdgs] = unpacked_reading[2] * _GYRO_ADJUST - self.gyro_z_err
                gyro_rdgs += 1
            elif sensor == 2:  # Accel
                unpacked_reading = unpack("<hhh", entry[1:7])
                h_a_xs[acc_rdgs] = unpacked_reading[0] * _ACCEL_ADJUST - self.acc_x_err
                h_a_ys[acc_rdgs] = unpacked_reading[1] * _ACCEL_ADJUST - self.acc_y_err
                h_a_zs[acc_rdgs] = unpacked_reading[2] * _ACCEL_ADJUST - self.acc_z_err
                acc_rdgs += 1
            j7 = j7_1
            j += 1
        return (
            ((sum(g_xs) / gyro_rdgs), (sum(g_ys) / gyro_rdgs), (sum(g_zs) / gyro_rdgs)),
            (
                (sum(h_a_xs) / acc_rdgs),
                (sum(h_a_ys) / acc_rdgs),
                (sum(h_a_zs) / acc_rdgs),
            ),
            list(zip(g_xs, g_ys, g_zs)),
            list(zip(h_a_xs, h_a_ys, h_a_zs)),
        )

    @micropython.native
    def decode_accel(self, reading: bytearray) -> tuple[float, float, float]:
        unpacked_reading = unpack("<hhhhhhh", reading)
        return (
            unpacked_reading[4] * _ACCEL_ADJUST - self.acc_x_err,
            unpacked_reading[5] * _ACCEL_ADJUST - self.acc_y_err,
            unpacked_reading[6] * _ACCEL_ADJUST - self.acc_z_err,
        )

    @micropython.native
    def decode_gyro(self, reading: bytearray) -> tuple[float, float, float]:
        unpacked_reading = unpack("<hhhhhhh", reading)
        return (
            unpacked_reading[1] * _GYRO_ADJUST - self.gyro_x_err,
            unpacked_reading[2] * _GYRO_ADJUST - self.gyro_y_err,
            unpacked_reading[3] * _GYRO_ADJUST - self.gyro_z_err,
        )

    @micropython.native
    def decode_temp(self, reading: bytearray) -> float:
        unpacked_reading = unpack("<hhhhhhh", reading)
        return unpacked_reading[0] / _TEMP_ADJUST + _TEMP_OFFSET

    @property
    def error(self) -> float:
        """
        Return the standard deviation of the sensor's error in meters per second per second

        :returns: The standard deviation of the decoded readings' error
        :rtype: float
        """
        return 1.05
