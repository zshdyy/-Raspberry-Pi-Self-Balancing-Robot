import pigpio

class Encoder:
    def __init__(self, pi, gpio_a, gpio_b, reverse=False):
        self.pi = pi
        self.gpio_a = gpio_a
        self.gpio_b = gpio_b
        self.reverse = reverse
        self.pos = 0

        self.pi.set_mode(gpio_a, pigpio.INPUT)
        self.pi.set_mode(gpio_b, pigpio.INPUT)
        self.pi.set_pull_up_down(gpio_a, pigpio.PUD_UP)
        self.pi.set_pull_up_down(gpio_b, pigpio.PUD_UP)

        self.cb_a = self.pi.callback(gpio_a, pigpio.EITHER_EDGE, self._pulse)
        self.cb_b = self.pi.callback(gpio_b, pigpio.EITHER_EDGE, self._pulse)

    def _pulse(self, gpio, level, tick):
        # 简单的单边沿计数或双边沿逻辑
        # 这里使用一种简化的异或逻辑判断方向
        a = self.pi.read(self.gpio_a)
        b = self.pi.read(self.gpio_b)

        if gpio == self.gpio_a:
            if a == b: self.pos += 1
            else: self.pos -= 1
        else:
            if a == b: self.pos -= 1
            else: self.pos += 1

    def read(self):
        """读取当前累计值"""
        return -self.pos if self.reverse else self.pos

    def read_and_reset(self):
        """读取并清零（用于计算速度）"""
        val = self.read()
        self.pos = 0
        return val