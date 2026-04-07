# drivers/imu.py
import smbus2
import math
import time

PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43

class MPU6050:
    def __init__(self, bus_num=1, address=0x68):
        self.bus = smbus2.SMBus(bus_num)
        self.address = address
        self.gyro_x_offset = 0.0 # 陀螺仪零偏
        self.init_device()

    def init_device(self):
        self.bus.write_byte_data(self.address, PWR_MGMT_1, 0x00)
        self.bus.write_byte_data(self.address, SMPLRT_DIV, 0x07)
        self.bus.write_byte_data(self.address, CONFIG, 0x06)
        self.bus.write_byte_data(self.address, GYRO_CONFIG, 0x18)
        self.bus.write_byte_data(self.address, ACCEL_CONFIG, 0x00)

    def calibrate(self, samples=300):
        """
        开机静止校准：计算陀螺仪的零点偏移
        """
        print(f"正在校准陀螺仪，请保持静止 {samples} 次采样...")
        sum_gx = 0
        for _ in range(samples):
            # 读取原始数据
            high = self.bus.read_byte_data(self.address, GYRO_XOUT_H)
            low = self.bus.read_byte_data(self.address, GYRO_XOUT_H + 1)
            val = (high << 8) | low
            if val > 32768: val -= 65536
            sum_gx += val
            time.sleep(0.005)

        # 计算平均偏移量 (单位: deg/s)
        # 16.4 是 2000deg/s 量程下的灵敏度
        self.gyro_x_offset = (sum_gx / samples) / 16.4
        print(f"校准完成! X轴零偏: {self.gyro_x_offset:.4f} deg/s")

    def read_raw_data(self, addr):
        high = self.bus.read_byte_data(self.address, addr)
        low = self.bus.read_byte_data(self.address, addr + 1)
        value = (high << 8) | low
        if value > 32768: value -= 65536
        return value

    def get_data(self):
        acc_x = self.read_raw_data(ACCEL_XOUT_H)
        acc_y = self.read_raw_data(ACCEL_XOUT_H + 2)
        acc_z = self.read_raw_data(ACCEL_XOUT_H + 4)
        gyro_x = self.read_raw_data(GYRO_XOUT_H)

        # 转换为物理量
        data = {
            'acc_y': acc_y / 16384.0,
            'acc_z': acc_z / 16384.0,
            # 这里减去零偏，彻底解决“随时间变化”的问题
            'gyro_x': (gyro_x / 16.4) - self.gyro_x_offset
        }
        return data

    def calculate_accel_angle(self, data):
        # 57.296 = 180/PI
        angle = math.atan2(data['acc_y'], data['acc_z']) * 57.296
        return angle