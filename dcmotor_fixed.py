import pygame
from pyftdi.i2c import I2cController
import time
import math
import sys
import os

# --- 定数定義 ---
# 足回りモーター
SPEED = 80.0
OMEGA_SCALE = 1.0
DEAD_ZONE = 0.15
LEFT_STICK_SENSITIVITY = 0.8
MOTOR_PWM_FREQ = 1000

# PCA9685アドレス
PCA_MOTORS_ADDR = 0x40
PCA_SERVOS_ADDR = 0x41

# アクチュエータ
ACTUATOR_SPEED = 80.0
ACTUATOR_MOTOR_NUMBER = 5
ACTUATOR_MOVE_TIME_DOWN = 10.0  # 下降時間
ACTUATOR_MOVE_TIME_UP = 8.0     # 上昇時間

# サーボモーター
SERVO_PWM_FREQ = 50
SERVO_PIN_0 = 0
SERVO_PIN_1 = 1
SERVO_PIN_2 = 2
SERVO_PIN_3 = 3
SERVO_PIN_4 = 4
SERVO0_ANGLES = [3, 40]
SERVO12_ANGLES = [0, 95]
SERVO34_ANGLES = [10, 75, 105, 145, 175]
SERVO_MIN_PULSE = 600
SERVO_MAX_PULSE = 2400

# PSコントローラーのボタンマッピング
PS_BUTTON_CROSS   = 0
PS_BUTTON_CIRCLE  = 1
PS_BUTTON_SQUARE  = 2
PS_BUTTON_TRIANGLE = 3
PS_BUTTON_DPAD_UP = 11
PS_BUTTON_DPAD_DOWN = 12

# PCA9685 レジスタアドレス
MODE1 = 0x00
PRESCALE = 0xFE
LED0_ON_L = 0x06

# モーターチャンネルのマッピング
MOTOR_CHANNELS = [
    (0, 1), (2, 3), (4, 5), (6, 7),
    (8, 9)
]

# --- ハードウェア制御クラスと関数 ---
class PCA9685:
    """PCA9685 I2C PWMコントローラを制御するクラス"""
    def __init__(self, i2c, address, freq):
        self.port = i2c.get_port(address)
        self.address = address
        self.reset()
        self.set_pwm_freq(freq)

    def reset(self):
        self.port.write_to(MODE1, bytes([0x00]))
        time.sleep(0.01)

    def set_pwm_freq(self, freq_hz):
        prescale_val = 25000000.0 / 4096.0 / float(freq_hz) - 1.0
        prescale = int(math.floor(prescale_val + 0.5))
        old_mode = self.port.read_from(MODE1, 1)[0]
        new_mode = (old_mode & 0x7F) | 0x10
        self.port.write_to(MODE1, bytes([new_mode]))
        self.port.write_to(PRESCALE, bytes([prescale]))
        self.port.write_to(MODE1, bytes([old_mode]))
        time.sleep(0.005)
        self.port.write_to(MODE1, bytes([old_mode | 0xa0]))
        time.sleep(0.005)
        print(f"PCA9685 (Addr: {self.address:#04x}) PWM周波数設定: {freq_hz}Hz")

    def set_pwm(self, channel, on, off):
        reg = LED0_ON_L + 4 * channel
        self.port.write_to(reg, bytes([on & 0xFF, on >> 8, off & 0xFF, off >> 8]))

    def set_duty(self, channel, duty):
        duty = max(0, min(100, duty))
        if duty == 0: self.set_pwm(channel, 0, 4096)
        elif duty == 100: self.set_pwm(channel, 4096, 0)
        else: self.set_pwm(channel, 0, int(4095 * duty / 100.0))

def set_motor_speed(pca, motor_number, speed):
    if not (pca and 1 <= motor_number <= len(MOTOR_CHANNELS)): return
    speed = max(-100, min(100, speed))
    ch_forward, ch_backward = MOTOR_CHANNELS[motor_number - 1]
    if speed > 0:
        pca.set_duty(ch_forward, speed); pca.set_duty(ch_backward, 0)
    elif speed < 0:
        pca.set_duty(ch_forward, 0); pca.set_duty(ch_backward, -speed)
    else:
        pca.set_duty(ch_forward, 0); pca.set_duty(ch_backward, 0)

def set_servo_angle(pca, channel, angle):
    if not pca: return
    angle = max(0, min(180, angle))
    pulse_us = SERVO_MIN_PULSE + (SERVO_MAX_PULSE - SERVO_MIN_PULSE) * angle / 180.0
    tick = int(4096 * (pulse_us / 1000000.0) * SERVO_PWM_FREQ)
    pca.set_pwm(channel, 0, tick)

def calculate_and_set_motor_speeds(pca, vx, vy, omega):
    m1 = vx + vy + omega; m2 = vx - vy - omega
    m3 = vx - vy + omega; m4 = vx + vy - omega
    max_val = max(abs(m1), abs(m2), abs(m3), abs(m4), 1.0)
    set_motor_speed(pca, 1, (m1 / max_val) * SPEED)
    set_motor_speed(pca, 2, (m2 / max_val) * SPEED)
    set_motor_speed(pca, 3, (m3 / max_val) * SPEED)
    set_motor_speed(pca, 4, (m4 / max_val) * SPEED)

# --- 状態表示関数 ---
def print_status(vx, vy, omega, states, pca_status):
    os.system('cls' if os.name == 'nt' else 'clear')
    print("--- PSコントローラー メカナム制御 ---")
    print("Ctrl+Cで終了します。\n")

    def make_bar(value, length=20):
        scaled_val = int(value * (length / 2)); bar = [' '] * length; center = length // 2
        bar_char = '■'
        if scaled_val > 0:
            for i in range(center, min(center + scaled_val, length)): bar[i] = bar_char
        elif scaled_val < 0:
            for i in range(max(center + scaled_val, 0), center): bar[i] = bar_char
        return f"[{''.join(bar)}]"

    print(" [移動・旋回]")
    print(f"   前進 (Vx): {vx: >+6.2f} {make_bar(vx)}")
    print(f"   右進 (Vy): {vy: >+6.2f} {make_bar(vy)}")
    print(f"   回転 (ω): {omega: >+6.2f} {make_bar(omega / OMEGA_SCALE)}")
    print("-" * 40)
    print(" [アクチュエータ・サーボ]")
    print(f"   △/十字      : {states['actuator_text']:>12s}")
    print(f"   × サーボ 0   : {states['servo0_angle']:>3d}°")
    print(f"   ○ サーボ 1&2 : {states['servo12_angle']:>3d}°")
    print(f"   □ サーボ 3&4 : {states['servo34_angle']:>3d}°")
    
    status_msg = "モーター・サーボ制御中..." if pca_status else "デモモード"
    print("\n" + status_msg)

# --- メイン実行ブロック ---
def main():
    pca_motors, pca_servos = None, None
    try:
        i2c = I2cController()
        i2c.configure('ftdi://ftdi:232h/1')
        pca_motors = PCA9685(i2c, PCA_MOTORS_ADDR, MOTOR_PWM_FREQ)
        pca_servos = PCA9685(i2c, PCA_SERVOS_ADDR, SERVO_PWM_FREQ)
        for i in range(16):
            pca_motors.set_pwm(i, 0, 0)
            pca_servos.set_pwm(i, 0, 0)
        print("2つのモータードライバーの初期化完了。")
        time.sleep(1)
    except Exception as e:
        print(f"ハードウェアエラー: {e}\nデモモードで起動します。")
        time.sleep(2)

    try:
        pygame.init()
        joystick = pygame.joystick.Joystick(0)
        joystick.init()
        print(f"コントローラーを検出: {joystick.get_name()}")
        time.sleep(1)
    except pygame.error:
        print("コントローラーが検出できませんでした。")
        sys.exit()

    print("キャリブレーション中...")
    neutral_offsets = [0.0] * joystick.get_numaxes()
    for _ in range(50):
        pygame.event.get()
        for i in range(joystick.get_numaxes()): neutral_offsets[i] += joystick.get_axis(i)
        time.sleep(0.01)
    for i in range(len(neutral_offsets)): neutral_offsets[i] /= 50.0
    print("キャリブレーション完了。")
    time.sleep(1)

    # --- 状態管理変数 ---
    # ★★★ ここで次のタイマー動作を記憶しています ★★★
    # 初期値が 'DOWN' なので、最初に△を押すと下降します。
    actuator_next_action = 'DOWN'
    actuator_is_moving_timed = False
    actuator_stop_time = 0
    actuator_manual_direction = 0
    actuator_display_text = "停止"
    
    servo0_idx, servo12_idx, servo34_idx = 0, 0, 0

    if pca_servos:
        set_servo_angle(pca_servos, SERVO_PIN_0, SERVO0_ANGLES[servo0_idx])
        set_servo_angle(pca_servos, SERVO_PIN_1, SERVO12_ANGLES[servo12_idx])
        set_servo_angle(pca_servos, SERVO_PIN_2, SERVO12_ANGLES[servo12_idx])
        set_servo_angle(pca_servos, SERVO_PIN_3, SERVO34_ANGLES[servo34_idx])
        set_servo_angle(pca_servos, SERVO_PIN_4, SERVO34_ANGLES[servo34_idx])
        print("サーボを初期位置に設定しました。")

    try:
        while True:
            if actuator_is_moving_timed and time.time() >= actuator_stop_time:
                set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, 0)
                actuator_is_moving_timed = False
                actuator_display_text = "停止"
            
            for event in pygame.event.get():
                if event.type == pygame.QUIT: return

                if event.type == pygame.JOYBUTTONDOWN:
                    if actuator_is_moving_timed:
                        actuator_is_moving_timed = False

                    if event.button == PS_BUTTON_DPAD_UP:
                        if actuator_manual_direction == -1: 
                            actuator_manual_direction = 0
                            set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, 0)
                            actuator_display_text = "停止"
                        else: 
                            actuator_manual_direction = 1
                            set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, ACTUATOR_SPEED)
                            actuator_display_text = "手動上昇 ▲"
                    
                    elif event.button == PS_BUTTON_DPAD_DOWN:
                        if actuator_manual_direction == 1: 
                            actuator_manual_direction = 0
                            set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, 0)
                            actuator_display_text = "停止"
                        else: 
                            actuator_manual_direction = -1
                            set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, -ACTUATOR_SPEED)
                            actuator_display_text = "手動下降 ▼"

                    # --- ★★★ ここが△ボタンのトグル動作部分です ★★★ ---
                    elif event.button == PS_BUTTON_TRIANGLE:
                        if not actuator_is_moving_timed and actuator_manual_direction == 0:
                            actuator_is_moving_timed = True
                            
                            # actuator_next_action の値によって動作を切り替えます
                            if actuator_next_action == 'DOWN':
                                # 下降動作を実行します
                                actuator_stop_time = time.time() + ACTUATOR_MOVE_TIME_DOWN
                                set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, -ACTUATOR_SPEED)
                                actuator_display_text = f"タイマー下降 ▼"
                                
                                # 次の動作を 'UP' (上昇) に設定し直します
                                actuator_next_action = 'UP'
                            else: # actuator_next_action が 'UP' の場合
                                # 上昇動作を実行します
                                actuator_stop_time = time.time() + ACTUATOR_MOVE_TIME_UP
                                set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, ACTUATOR_SPEED)
                                actuator_display_text = f"タイマー上昇 ▲"
                                
                                # 次の動作を 'DOWN' (下降) に設定し直します
                                actuator_next_action = 'DOWN'
                    
                    elif event.button == PS_BUTTON_CROSS:
                        servo0_idx = (servo0_idx + 1) % len(SERVO0_ANGLES)
                        set_servo_angle(pca_servos, SERVO_PIN_0, SERVO0_ANGLES[servo0_idx])
                    
                    elif event.button == PS_BUTTON_CIRCLE:
                        servo12_idx = (servo12_idx + 1) % len(SERVO12_ANGLES)
                        angle = SERVO12_ANGLES[servo12_idx]
                        set_servo_angle(pca_servos, SERVO_PIN_1, angle)
                        set_servo_angle(pca_servos, SERVO_PIN_2, angle)

                    elif event.button == PS_BUTTON_SQUARE:
                        servo34_idx = (servo34_idx + 1) % len(SERVO34_ANGLES)
                        angle = SERVO34_ANGLES[servo34_idx]
                        set_servo_angle(pca_servos, SERVO_PIN_3, angle)
                        set_servo_angle(pca_servos, SERVO_PIN_4, angle)

                elif event.type == pygame.JOYBUTTONUP:
                    if event.button == PS_BUTTON_DPAD_UP or event.button == PS_BUTTON_DPAD_DOWN:
                        if actuator_manual_direction != 0:
                            actuator_manual_direction = 0
                            set_motor_speed(pca_motors, ACTUATOR_MOTOR_NUMBER, 0)
                            actuator_display_text = "停止"
            
            # --- スティック・トリガーの連続入力処理 ---
            joy_lx = joystick.get_axis(0) - neutral_offsets[0]
            joy_ly = -(joystick.get_axis(1) - neutral_offsets[1])
            
            vy = (joy_lx * LEFT_STICK_SENSITIVITY) if abs(joy_lx) > DEAD_ZONE else 0.0
            vx = (joy_ly * LEFT_STICK_SENSITIVITY) if abs(joy_ly) > DEAD_ZONE else 0.0

            vy, vx = max(-1.0, min(1.0, vy)), max(-1.0, min(1.0, vx))
            
            try:
                l2_val = max(0.0, (joystick.get_axis(2) - neutral_offsets[2]) / (1.0 - neutral_offsets[2]))
                r2_val = max(0.0, (joystick.get_axis(5) - neutral_offsets[5]) / (1.0 - neutral_offsets[5]))
            except (IndexError, ZeroDivisionError):
                l2_val, r2_val = 0.0, 0.0

            omega = (r2_val - l2_val) * OMEGA_SCALE

            # --- 状態表示 ---
            current_states = {
                'actuator_text': actuator_display_text,
                'servo0_angle': SERVO0_ANGLES[servo0_idx],
                'servo12_angle': SERVO12_ANGLES[servo12_idx],
                'servo34_angle': SERVO34_ANGLES[servo34_idx],
            }
            print_status(vx, vy, omega, current_states, pca_motors is not None)

            if pca_motors:
                calculate_and_set_motor_speeds(pca_motors, vx, vy, omega)
            
            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\n\nプログラムが中断されました。")
    finally:
        print("終了処理中...")
        if pca_motors:
            for i in range(1, 6): set_motor_speed(pca_motors, i, 0)
            print("基板1 (モーター/アクチュエータ) を停止しました。")
        if pca_servos:
            for i in range(16): pca_servos.set_pwm(i, 0, 0)
            print("基板2 (サーボ) を停止しました。")
        pygame.quit()
        print("プログラムを終了します。")

if __name__ == '__main__':
    main()