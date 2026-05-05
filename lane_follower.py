import cv2
import numpy as np
import time
from gpiozero import Motor, PWMOutputDevice

# -------- Config --------
motorA = Motor(forward=27, backward=17)
motorB = Motor(forward=22, backward=23)

pwmA = PWMOutputDevice(18, frequency=2000)
pwmB = PWMOutputDevice(13, frequency=2000)

W, H = 640, 480
ROI_START_RATIO = 0.55

MIN_PWM = 0.40
BASE_SPEED = 0.55
MAX_SPEED = 1.00

Kp = 0.0040
Kd = 0.0010

STEER_MAX = 0.40

# -------- State --------
prev_error = 0.0
prev_time = time.time()

# -------- Functions --------

def apply_min_pwm(x):
    if x <= 0.0:
        return 0.0
    return float(max(x, MIN_PWM))


def set_motors(steer, base):
    left = float(np.clip(base + steer, 0.0, MAX_SPEED))
    right = float(np.clip(base - steer, 0.0, MAX_SPEED))

    left = apply_min_pwm(left)
    right = apply_min_pwm(right)

    pwmA.value = left
    pwmB.value = right

    motorA.forward()
    motorB.forward()


def detect_lane(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower = np.array([0, 0, 60])
    upper = np.array([180, 60, 215])

    mask = cv2.inRange(hsv, lower, upper)

    h = frame.shape[0]
    y0 = int(h * ROI_START_RATIO)
    mask[:y0, :] = 0

    kernel = np.ones((7, 7), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    num, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)

    if num <= 1:
        return None, mask

    areas = stats[1:, cv2.CC_STAT_AREA]
    i = int(np.argmax(areas)) + 1

    if stats[i, cv2.CC_STAT_AREA] < 2000:
        return None, mask

    cx, cy = centroids[i]
    return cx, mask


# -------- Main --------

cap = cv2.VideoCapture(0)

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    frame = cv2.resize(frame, (W, H))

    cx, mask = detect_lane(frame)

    if cx is not None:
        error = cx - (W / 2)

        now = time.time()
        dt = max(now - prev_time, 0.001)
        derivative = (error - prev_error) / dt

        steer = (Kp * error) + (Kd * derivative)
        steer = float(np.clip(steer, -STEER_MAX, STEER_MAX))

        set_motors(steer, BASE_SPEED)

        prev_error = error
        prev_time = now
    else:
        pwmA.value = 0
        pwmB.value = 0

    cv2.imshow("Mask", mask)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
