"""
HELIOS ☀ — 카메라 미러링 (상체 팔 따라하기) — USB 버전
======================================================
웹캠으로 사람 팔 각도를 계산해서, USB 시리얼로 로봇에 보냄.
로봇에는 helios_mirror.ino (USB 버전) 를 올려둬야 함.

상체 8채널: MediaPipe 3D 좌표로 목, 허리, 양쪽 어깨와 팔꿈치를 계산합니다.
양쪽 귀, 어깨, 손목, 골반이 보이도록 정면에 서세요.
Neck/Waist는 홈 대비 회전 명령(도)이며 --는 추적이 불확실한 상태입니다.

필요 설치 (터미널에서 한 번):
  py -3.12 -m pip install opencv-python "mediapipe==0.10.14" pyserial numpy
  (이미 mediapipe 등 깔았으면 pyserial 만 추가로: py -3.12 -m pip install pyserial)

실행:
  python mirror.py                         # Full, USB 미러링
  python mirror.py --camera 1 --preview     # DroidCam
  python mirror.py --preview               # 로봇 없이 확인
  python mirror.py --model lite --preview  # 저사양 모델 비교
  w 키로 미러링과 차렷 전환
종료: 영상 창에서 q 키

⚠ 실행 전 아두이노 IDE의 시리얼 모니터는 닫아두세요 (포트 충돌).
"""

import argparse
import math
import time
import sys
import cv2
import mediapipe as mp
import numpy as np
import serial
import serial.tools.list_ports

# ---- 설정 ----
PORT = ""                    # 비워두면 자동 탐색. 안 되면 "COM5" 처럼 직접 지정
BAUD = 115200
SEND_HZ = 15                 # 초당 전송 횟수
SMOOTH = 0.5                 # 각도 부드럽게 (0=즉시, 1=아주 느림)
FLIP_LEFT_RIGHT = True       # 좌우가 반대로 움직이면 True 로

# 각 동작의 민감도 (움직임이 부족/과하면 숫자 조정)
HEAD_SCALE = 1.0             # 어깨에 대한 머리 회전 배율
WAIST_SCALE = 1.0            # 골반에 대한 몸통 회전 배율
YAW_DEADBAND = 3.0           # 정면에서 작은 추정 오차 무시 (도)
HOME = {0: 98, 1: 94, 2: 94, 3: 5, 4: 0, 5: 90, 6: 178, 7: 180}
MIN_VISIBILITY = 0.5

mp_pose = mp.solutions.pose
mp_draw = mp.solutions.drawing_utils


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _arm(world, shoulder, elbow, wrist, outward, forward):
    """몸통 기준으로 옆 벌림과 앞으로 들기를 분리하고 팔꿈치 굽힘을 구한다."""
    upper = world[elbow] - world[shoulder]
    forearm = world[wrist] - world[elbow]
    length = np.linalg.norm(upper)
    if length < 0.03:
        return None, None, None
    upper /= length
    lateral = float(upper @ outward)
    front = float(upper @ forward)
    down = float(upper[1])
    # 완전히 옆으로 벌리면 앞뒤 투영이 작아서 각도 잡음이 커진다.
    pitch = math.degrees(math.atan2(max(0.0, front), max(0.0, down)))
    pitch *= min(1.0, math.hypot(front, down) / 0.25)
    roll = math.degrees(math.atan2(max(0.0, lateral), math.hypot(front, down)))
    if down < 0:
        # Blend above shoulder height so depth noise cannot flip the roll angle.
        side_weight = clamp((lateral - abs(front)) / 0.35, 0.0, 1.0)
        roll += (180 - 2 * roll) * side_weight
        pitch = max(pitch, 90 * (1 - side_weight) * min(1.0, -down / 0.25))
    fore_length = np.linalg.norm(forearm)
    bend = None
    if np.isfinite(fore_length) and fore_length >= 0.03:
        cosine = float(upper @ forearm) / fore_length
        bend = math.degrees(math.acos(clamp(cosine, -1, 1)))
    return pitch, roll, bend


def _relative_yaw(base, axis):
    """동일한 방향으로 정의한 두 좌우 축 사이의 부호 있는 수평 회전각."""
    bx, bz = base[0], base[2]
    ax, az = axis[0], axis[2]
    dot = bx * ax + bz * az
    if not math.isfinite(dot) or dot <= 0:
        return None  # 축이 뒤집히거나 90도 이상이면 잘못된 추정으로 처리
    angle = math.degrees(math.atan2(bx * az - bz * ax, dot))
    return 0.0 if abs(angle) < YAW_DEADBAND else angle


def compute_servo_angles(lm, world_lm):
    def visible(i):
        return lm[i].visibility >= MIN_VISIBILITY

    targets = {}
    if world_lm is None or not (visible(11) and visible(12)):
        return targets

    # 미터 단위의 xyz를 사용한다. 정면에서 카메라 쪽이 -Z.
    world = np.array([(p.x, p.y, p.z) for p in world_lm], dtype=float)
    right = world[12] - world[11]
    right[1] = 0
    width = np.linalg.norm(right)
    if not np.isfinite(width) or width < 0.08:
        return targets
    # XZ 평면에서 귀-어깨, 어깨-골반의 상대 회전만 추적한다.
    # 몸을 통째로 돌리거나 좌우로 이동해도 관절 각도는 변하지 않는다.
    sign = -1 if FLIP_LEFT_RIGHT else 1
    if visible(7) and visible(8):
        ears = world[8] - world[7]
        if math.hypot(ears[0], ears[2]) >= 0.05:
            neck = _relative_yaw(right, ears)
            if neck is not None:
                targets[0] = round(clamp(HOME[0] + sign * neck * HEAD_SCALE, 17, 179))
    if visible(23) and visible(24):
        hips = world[24] - world[23]
        if math.hypot(hips[0], hips[2]) >= 0.08:
            waist = _relative_yaw(hips, right)
            if waist is not None:
                targets[1] = round(clamp(HOME[1] + sign * waist * WAIST_SCALE, 8, 180))

    right /= width
    forward = np.array([right[2], 0.0, -right[0]])
    if forward[2] > 0:
        forward *= -1
    for shoulder, axis in ((12, right), (11, -right)):
        elbow, wrist = shoulder + 2, shoulder + 4
        if not visible(elbow) or not np.isfinite(world[elbow]).all():
            continue
        pitch, roll, bend = _arm(world, shoulder, elbow, wrist, axis, forward)
        if pitch is None:
            continue
        robot_right = (shoulder == 12) != FLIP_LEFT_RIGHT
        ch, sign = (2, 1) if robot_right else (5, -1)
        targets[ch] = round(clamp(HOME[ch] + sign * pitch, 0, 180))
        targets[ch + 1] = round(clamp(HOME[ch + 1] + sign * roll, 0, 180))
        if visible(wrist) and bend is not None:
            targets[ch + 2] = round(clamp(bend, 0, 130) if robot_right
                                    else clamp(180 - bend, 70, 180))
    return targets


def find_port():
    if PORT:
        return PORT
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("!! 시리얼 포트를 못 찾음. 로봇 USB 연결 확인.")
        sys.exit(1)
    # ESP32/Arduino 로 보이는 포트 우선
    for p in ports:
        desc = (p.description or "").lower()
        if any(k in desc for k in ("esp32", "arduino", "usb serial", "cp210", "ch340")):
            print(f"포트 자동 선택: {p.device}  ({p.description})")
            return p.device
    # 못 고르면 목록 보여주고 첫 번째 사용
    print("포트 목록:")
    for p in ports:
        print(f"  - {p.device}  ({p.description})")
    print(f"→ 첫 번째 사용: {ports[0].device} (틀리면 위 PORT 에 직접 지정)")
    return ports[0].device


def open_serial():
    port = find_port()
    print(f"'{port}' 연결 중...")
    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = BAUD
        ser.timeout = 0.1
        ser.write_timeout = 0.5
        # ESP32-S3 내장 USB CDC는 DTR이 켜져야 데이터가 흐름 (시리얼 모니터와 동일)
        ser.dtr = True
        ser.rts = False
        ser.open()
    except Exception as e:
        print("!! 포트 열기 실패:", e)
        print("   → 아두이노 시리얼 모니터가 열려 있으면 닫으세요 (포트 충돌).")
        return
    time.sleep(2.0)   # 보드 안정화 대기
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser


def main():
    parser = argparse.ArgumentParser(description="HELIOS USB mirror")
    parser.add_argument("--model", choices=("lite", "full"), default="full")
    parser.add_argument("--preview", action="store_true", help="Camera only, no serial output")
    parser.add_argument("--camera", type=int, default=0, help="Camera index (default: 0, DroidCam: 1 if listed second)")
    args = parser.parse_args()
    if args.camera < 0:
        parser.error("--camera must be 0 or higher")
    ser = None if args.preview else open_serial()
    if not args.preview and ser is None:
        return
    cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"!! {args.camera}번 카메라를 열 수 없습니다. 다른 프로그램(줌 등)이 쓰는지 확인.")
        if ser is not None:
            ser.close()
        return
    # 성능: 해상도 낮추고 버퍼 최소화 (끊김 방지)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    print(f"{args.camera}번 카메라 시작! (창에서 q 로 종료)")

    pose = mp_pose.Pose(model_complexity=int(args.model == "full"),
                        min_detection_confidence=0.5,
                        min_tracking_confidence=0.5)
    last_seen = {ch: 0.0 for ch in HOME}
    previous = time.monotonic()
    fps = 0.0
    smoothed = dict(HOME)
    mirroring = True           # 시작부터 따라하기 ON (w 키로 잠깐 멈췄다 켤 수 있음)
    interval = 1.0 / SEND_HZ
    last = 0.0

    while cap.isOpened():
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = pose.process(rgb)

        if res.pose_landmarks:
            mp_draw.draw_landmarks(frame, res.pose_landmarks,
                                   mp_pose.POSE_CONNECTIONS)

        now = time.monotonic()
        fps = 0.9 * fps + 0.1 / max(now - previous, 0.001)
        previous = now
        targets = {}
        if mirroring and res.pose_landmarks:
            world = res.pose_world_landmarks
            targets = compute_servo_angles(res.pose_landmarks.landmark,
                                           world.landmark if world else None)
        # 잠깐 가려진 관절은 유지하고, 0.3초 이상 놓치면 그 관절만 홈으로 복귀.
        for ch, home in HOME.items():
            if ch in targets:
                last_seen[ch] = now
                val = targets[ch]
            elif mirroring and now - last_seen[ch] < 0.3:
                continue
            else:
                val = home
            smoothed[ch] = smoothed[ch] * SMOOTH + val * (1 - SMOOTH)

        if ser is not None and now - last >= interval:
            last = now
            msg = ",".join(f"{ch}:{int(a)}" for ch, a in smoothed.items())
            try:
                ser.write((msg + "\n").encode())
            except Exception as e:
                print("전송 오류:", e)

        label = "MIRRORING ON  (w=stop, q=quit)" if mirroring else "HOME  (press w to start)"
        color = (0, 255, 0) if mirroring else (0, 180, 255)
        cv2.putText(frame, label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        mode = "PREVIEW" if args.preview else "USB"
        right = str(targets[4]) if 4 in targets else "--"
        left = str(180 - targets[7]) if 7 in targets else "--"
        info = f"{mode} Cam {args.camera} {args.model} {fps:.1f} FPS | Elbow R {right} L {left}"
        cv2.putText(frame, info, (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)
        neck = f"{targets[0] - HOME[0]:+d}" if 0 in targets else "--"
        waist = f"{targets[1] - HOME[1]:+d}" if 1 in targets else "--"
        cv2.putText(frame, f"Neck {neck}  Waist {waist} deg", (10, 84),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)
        cv2.imshow("HELIOS mirror (w=toggle, q=quit)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('w'):
            mirroring = not mirroring

    cap.release()
    cv2.destroyAllWindows()
    pose.close()
    if ser is not None:
        ser.close()
    print("종료.")


if __name__ == "__main__":
    main()
