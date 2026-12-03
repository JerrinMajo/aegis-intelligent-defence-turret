
import cv2
import serial
import time
import math

CAMERA_INDEX = 1
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 30

SERIAL_PORT = "COM3"
BAUD_RATE = 9600

MIN_ANGLE = 20
MAX_ANGLE = 160

PAN_ANGLE = 90
TILT_ANGLE = 90

GAIN = 0.22
DEAD_ZONE = 6
MIN_TARGET_SIZE = 800

MAX_STEP = 3

MODE = "TRACK"

def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))

def nothing(value):
    pass

def send_servo_command(connection, pan, tilt):
    command = f"P{int(pan)},T{int(tilt)}\n"
    connection.write(command.encode())

def create_trackbars():
    cv2.namedWindow("HSV Controls")

    cv2.createTrackbar("H Low", "HSV Controls", 35, 179, nothing)
    cv2.createTrackbar("H High", "HSV Controls", 85, 179, nothing)
    cv2.createTrackbar("S Low", "HSV Controls", 60, 255, nothing)
    cv2.createTrackbar("S High", "HSV Controls", 255, 255, nothing)
    cv2.createTrackbar("V Low", "HSV Controls", 50, 255, nothing)
    cv2.createTrackbar("V High", "HSV Controls", 255, 255, nothing)

def get_hsv_values():
    h_low = cv2.getTrackbarPos("H Low", "HSV Controls")
    h_high = cv2.getTrackbarPos("H High", "HSV Controls")
    s_low = cv2.getTrackbarPos("S Low", "HSV Controls")
    s_high = cv2.getTrackbarPos("S High", "HSV Controls")
    v_low = cv2.getTrackbarPos("V Low", "HSV Controls")
    v_high = cv2.getTrackbarPos("V High", "HSV Controls")

    lower = (h_low, s_low, v_low)
    upper = (h_high, s_high, v_high)

    return lower, upper

def detect_object(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower, upper = get_hsv_values()

    mask = cv2.inRange(hsv, lower, upper)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    target = None
    largest_area = 0

    for contour in contours:
        area = cv2.contourArea(contour)

        if area > MIN_TARGET_SIZE and area > largest_area:
            largest_area = area
            target = contour

    return mask, target

def update_tracking(target, frame_width, frame_height, pan, tilt):
    if target is None:
        return pan, tilt, None

    x, y, w, h = cv2.boundingRect(target)

    center_x = x + w // 2
    center_y = y + h // 2

    error_x = center_x - frame_width // 2
    error_y = center_y - frame_height // 2

    if abs(error_x) > DEAD_ZONE:
        pan_change = error_x * GAIN / 10
        pan_change = clamp(pan_change, -MAX_STEP, MAX_STEP)
        pan += pan_change

    if abs(error_y) > DEAD_ZONE:
        tilt_change = error_y * GAIN / 10
        tilt_change = clamp(tilt_change, -MAX_STEP, MAX_STEP)
        tilt += tilt_change

    pan = clamp(pan, MIN_ANGLE, MAX_ANGLE)
    tilt = clamp(tilt, MIN_ANGLE, MAX_ANGLE)

    return pan, tilt, (x, y, w, h)

def scan_movement(pan, tilt, direction):
    pan += direction * 2

    if pan >= MAX_ANGLE:
        pan = MAX_ANGLE
        direction = -1

    elif pan <= MIN_ANGLE:
        pan = MIN_ANGLE
        direction = 1

    return pan, tilt, direction

def main():
    global PAN_ANGLE, TILT_ANGLE, MODE

    try:
        connection = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=1
        )
        time.sleep(2)
        connection.reset_input_buffer()

    except serial.SerialException as error:
        print("Arduino connection failed:", error)
        return

    camera = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)

    if not camera.isOpened():
        print("Camera could not be opened.")
        connection.close()
        return

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)
    camera.set(cv2.CAP_PROP_FPS, CAMERA_FPS)

    create_trackbars()

    send_servo_command(connection, PAN_ANGLE, TILT_ANGLE)

    scan_direction = 1
    last_command = 0

    print("AEGIS Vision System Started")
    print("T: Tracking")
    print("S: Scan")
    print("M: Manual")
    print("Arrow keys: Manual movement")
    print("Q: Quit")

    while True:
        success, frame = camera.read()

        if not success:
            print("Camera frame unavailable.")
            break

        frame = cv2.flip(frame, 1)

        height, width = frame.shape[:2]

        center_x = width // 2
        center_y = height // 2

        cv2.line(frame, (center_x - 15, center_y),
                 (center_x + 15, center_y), (255, 255, 255), 1)

        cv2.line(frame, (center_x, center_y - 15),
                 (center_x, center_y + 15), (255, 255, 255), 1)

        mask, target = detect_object(frame)

        if MODE == "TRACK":
            PAN_ANGLE, TILT_ANGLE, box = update_tracking(
                target,
                width,
                height,
                PAN_ANGLE,
                TILT_ANGLE
            )

            if box is not None:
                x, y, w, h = box

                cv2.rectangle(
                    frame,
                    (x, y),
                    (x + w, y + h),
                    (0, 255, 0),
                    2
                )

                cv2.circle(
                    frame,
                    (x + w // 2, y + h // 2),
                    5,
                    (0, 0, 255),
                    -1
                )

                cv2.putText(
                    frame,
                    "TARGET DETECTED",
                    (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

        elif MODE == "SCAN":
            PAN_ANGLE, TILT_ANGLE, scan_direction = scan_movement(
                PAN_ANGLE,
                TILT_ANGLE,
                scan_direction
            )

        current_time = time.time()

        if current_time - last_command >= 0.05:
            if MODE != "MANUAL":
                send_servo_command(
                    connection,
                    PAN_ANGLE,
                    TILT_ANGLE
                )
            else:
                send_servo_command(
                    connection,
                    PAN_ANGLE,
                    TILT_ANGLE
                )

            last_command = current_time

        cv2.putText(
            frame,
            f"MODE: {MODE}",
            (15, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 255),
            2
        )

        cv2.putText(
            frame,
            f"PAN: {int(PAN_ANGLE)}  TILT: {int(TILT_ANGLE)}",
            (15, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 255),
            2
        )

        cv2.imshow("AEGIS Camera Feed", frame)
        cv2.imshow("Object Detection Mask", mask)

        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            break

        elif key == ord('t'):
            MODE = "TRACK"

        elif key == ord('s'):
            MODE = "SCAN"

        elif key == ord('m'):
            MODE = "MANUAL"

        elif MODE == "MANUAL":
            if key == 82:
                TILT_ANGLE -= 3
            elif key == 84:
                TILT_ANGLE += 3
            elif key == 81:
                PAN_ANGLE -= 3
            elif key == 83:
                PAN_ANGLE += 3

            PAN_ANGLE = clamp(PAN_ANGLE, MIN_ANGLE, MAX_ANGLE)
            TILT_ANGLE = clamp(TILT_ANGLE, MIN_ANGLE, MAX_ANGLE)

    camera.release()
    connection.close()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
