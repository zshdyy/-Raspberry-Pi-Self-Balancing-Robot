import pigpio

class Motor:
    def __init__(self, pi, pin_pwm, pin_in1, pin_in2):
        self.pi = pi
        self.pin_pwm = pin_pwm
        self.pin_in1 = pin_in1
        self.pin_in2 = pin_in2

        # 初始化引脚模式为输出
        self.pi.set_mode(self.pin_pwm, pigpio.OUTPUT)
        self.pi.set_mode(self.pin_in1, pigpio.OUTPUT)
        self.pi.set_mode(self.pin_in2, pigpio.OUTPUT)

        # 配置 PWM: 范围 0-10000，频率 1kHz
        self.pi.set_PWM_range(self.pin_pwm, 10000)
        self.pi.set_PWM_frequency(self.pin_pwm, 1000)

    def set_speed(self, pwm_value):
        """
        设置电机速度和方向
        pwm_value: 范围 -7200 到 +7200 (参考原 STM32 代码限幅)
        """
        # 1. 限幅 (对应 control.c 中的 PWM_Limit)
        limit = 6900
        if pwm_value > limit: pwm_value = limit
        if pwm_value < -limit: pwm_value = -limit

        # 取绝对值作为占空比基础
        duty = abs(int(pwm_value))

        # 2. 设置方向 (对应 control.c: Set_Pwm)
        # 逻辑：IN1=1, IN2=0 正转; IN1=0, IN2=1 反转
        if pwm_value > 0:
            self.pi.write(self.pin_in1, 1)
            self.pi.write(self.pin_in2, 0)
        elif pwm_value < 0:
            self.pi.write(self.pin_in1, 0)
            self.pi.write(self.pin_in2, 1)
        else:
            self.pi.write(self.pin_in1, 0)
            self.pi.write(self.pin_in2, 0)

        # 3. 设置 PWM 占空比
        # 将 STM32 的 PWM 值 (最大7200) 映射到 pigpio 的范围 (最大10000)
        scaled_duty = int((duty / 7200.0) * 10000)

        # 防止计算误差导致越界
        if scaled_duty > 10000: scaled_duty = 10000

        self.pi.set_PWM_dutycycle(self.pin_pwm, scaled_duty)

    def stop(self):
        self.set_speed(0)