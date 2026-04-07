import time
import signal
import sys
import pigpio
import config
import traceback
from drivers.imu import MPU6050
from drivers.motor import Motor
from drivers.encoder import Encoder  # <--- 新增导入
from algorithms.filters import KalmanFilter
from algorithms.pid import BalancePID

# 全局变量
pi = None
motor_l = None
motor_r = None

# --- 速度环全局变量 ---
velocity_integral = 0   # 速度积分（位移）
encoder_low_pass = 0    # 速度低通滤波值

def cleanup():
    """紧急停车"""
    print("\n!!! 紧急停车 !!!")
    if motor_l: motor_l.stop()
    if motor_r: motor_r.stop()
    if pi: pi.stop()

def signal_handler(sig, frame):
    cleanup()
    sys.exit(0)

def velocity_control(enc_l_speed, enc_r_speed):
    """
    速度环控制逻辑 (复刻 STM32 算法)
    :param enc_l_speed: 左轮单位时间内的脉冲数
    :param enc_r_speed: 右轮单位时间内的脉冲数
    """
    global velocity_integral, encoder_low_pass

    # 1. 计算当前测量速度 (左右编码器之和)
    # 理想情况下 target_speed = 0，所以偏差就是 0 - measured_speed
    # 但 STM32 源码里是反着用的：Encoder_Least = (Left + Right)
    current_speed = enc_l_speed + enc_r_speed

    # 2. 低通滤波 (过滤编码器噪声)
    # 对应 C 代码: Encoder_bias *= 0.84; Encoder_bias += Encoder_Least*0.16;
    encoder_low_pass = (encoder_low_pass * 0.9) + (current_speed * 0.1)

    # 3. 积分项 (累积位移，让车回到原点)
    velocity_integral += encoder_low_pass

    # 积分限幅 (防止长时间倒地后积分过大)
    if velocity_integral > 5000: velocity_integral = 5000
    if velocity_integral < -5000: velocity_integral = 5000

    # 4. 计算输出 PWM
    # 速度环通常是负反馈：如果车向前跑(speed>0)，需要产生向后的力(PWM<0)来制动
    # 对应 C 代码: velocity = -Encoder_bias * Kp - Encoder_Integral * Ki
    vel_pwm = (encoder_low_pass * config.VELOCITY_KP) + (velocity_integral * config.VELOCITY_KI)

    return vel_pwm

def main():
    global pi, motor_l, motor_r

    pi = pigpio.pi()
    if not pi.connected:
        print("无法连接 pigpio")
        return

    try:
        print("初始化电机和编码器...")
        motor_l = Motor(pi, config.PIN_MOTOR_L_PWM, config.PIN_MOTOR_L_IN1, config.PIN_MOTOR_L_IN2)
        motor_r = Motor(pi, config.PIN_MOTOR_R_PWM, config.PIN_MOTOR_R_IN1, config.PIN_MOTOR_R_IN2)

        # 初始化编码器 (注意：如果发现车子越跑越快，可能需要把 reverse=False 改成 True，或者反过来)
        enc_l = Encoder(pi, config.PIN_ENC_L_A, config.PIN_ENC_L_B, reverse=False)
        enc_r = Encoder(pi, config.PIN_ENC_R_A, config.PIN_ENC_R_B, reverse=True) # 右轮通常是反装的，可能需要反转

        print("初始化传感器 (静止)...")
        imu = MPU6050()
        imu.calibrate(samples=300)

        kf = KalmanFilter()
        # 直立环 PID
        pid_bal = BalancePID(kp=config.BALANCE_KP, kd=config.BALANCE_KD, target_angle=config.MECHANICAL_ZERO_ANGLE)

        print("开始平衡控制! 按 Ctrl+C 退出")
        time.sleep(1)

        loop_count = 0
        velocity_pwm = 0 # 速度环输出缓存

        # 强制锁频参数
        TARGET_DT = 0.005 # 5ms = 200Hz

        while True:
            # === 1. 时间同步起点 ===
            start_time = time.time()

            # --- A. 获取传感器数据 ---
            try:
                data = imu.get_data()
            except Exception:
                continue

            acc_angle = imu.calculate_accel_angle(data)
            gyro_rate = data['gyro_x']

            # --- B. 姿态解算 (dt 锁死为 0.005) ---
            angle = kf.compute(acc_angle, gyro_rate, TARGET_DT)

            # --- C. 倒地保护 ---
            if abs(angle - config.MECHANICAL_ZERO_ANGLE) > 40:
                 # 倒地时清空速度积分，防止扶起来瞬间疯转
                velocity_integral = 0
                motor_l.stop()
                motor_r.stop()
                # 简单等待直到扶起来，或者直接抛出异常
                # 这里我们选择暂停输出但不退出，方便调试
                continue

            # --- D. 速度环计算 (每 2 次循环计算一次，即 10ms，频率 100Hz) ---
            # 也可以每次都算，STM32源码是10ms一次
            loop_count += 1
            if loop_count % 2 == 0:
                # 读取过去 10ms 内的脉冲增量，并清零计数器

                speed_r = enc_r.read_and_reset()
                speed_l = enc_l.read_and_reset()
                 #在速度环计算的地方
                #if loop_count % 50 == 0:
                    #print(f"L: {speed_l} | R: {speed_r}")
                velocity_pwm = velocity_control(speed_l, speed_r)

            # --- E. 直立环计算 ---
            balance_pwm = pid_bal.compute(angle, gyro_rate)

            # --- F. 最终融合 (串级 PID 核心) ---
            # 最终 PWM = 直立环(维持平衡) - 速度环(位置修正)
            # 注意符号：STM32源码里是 Balance + Velocity，但因为Velocity计算里带了负号
            # 我们这里假设: 前倾->angle变大->balance_pwm变大(向前)
            #               向前跑->speed变大->velocity_control算出正值
            #               我们需要减去这个速度项来制动

            final_pwm = balance_pwm - velocity_pwm

            # === 摩擦力补偿 (针对 final_pwm) ===
            if final_pwm > 0:
                final_pwm += config.MOTOR_BASE_PWM
            elif final_pwm < 0:
                final_pwm -= config.MOTOR_BASE_PWM

            # 限幅
            if final_pwm > 10000: final_pwm = 10000
            if final_pwm < -10000: final_pwm = -10000

            # --- G. 执行电机 ---
            motor_l.set_speed(int(final_pwm))
            motor_r.set_speed(int(final_pwm))

            # --- H. 强制锁频 (Busy Wait) ---
            # 这是保证 PID 稳定的关键，不要用 sleep，用死循环空转
            while (time.time() - start_time) < TARGET_DT:
                pass

            # 调试打印 (每 0.5 秒打印一次)
            #if loop_count % 100 == 0:
                 #print(f"Angle:{angle:5.2f} | Bal_PWM:{int(balance_pwm):4} | Vel_PWM:{int(velocity_pwm):4} | Total:{int(final_pwm):4}")

    except Exception as e:
        print(f"\n错误: {e}")
        traceback.print_exc()
    finally:
        cleanup()

signal.signal(signal.SIGINT, signal_handler)

if __name__ == "__main__":
    main()