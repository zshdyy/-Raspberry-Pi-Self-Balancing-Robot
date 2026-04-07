# config.py - 硬件接口定义

# --- 电机驱动接口 (BCM编码) ---
# 左轮 (对应 STM32 A8/B14/B15)
PIN_MOTOR_L_PWM = 12
PIN_MOTOR_L_IN1 = 5
PIN_MOTOR_L_IN2 = 6

# 右轮 (对应 STM32 A11/B12/B13)
PIN_MOTOR_R_PWM = 13
PIN_MOTOR_R_IN1 = 19
PIN_MOTOR_R_IN2 = 26

# --- 编码器接口 (BCM编码) ---
# 左轮 (对应 STM32 A0/A1)
PIN_ENC_L_A = 23
PIN_ENC_L_B = 24

# 右轮 (对应 STM32 B6/B7)
PIN_ENC_R_A = 27
PIN_ENC_R_B = 17

# --- IMU 接口 (I2C) ---
# 树莓派默认 I2C-1 (GPIO 2/3)，对应 STM32 B8/B9
IMU_BUS_NUM = 1
IMU_ADDRESS = 0x68  # MPU6050 默认地址

# --- 机械参数 ---
WHEEL_DIAMETER = 67.0  # mm
ENCODER_PRECISION = 13 # 编码器线数
REDUCTION_RATIO = 30   # 减速比