"""저장된 지게차 영상으로 직선 이동 판정을 재생한다."""

import argparse
import json
from math import isfinite

from .forklift_line_jog import evaluate_jog, JogRequest, LineCalibration


def main() -> None:
    """저장 영상의 시간·속도 제안·정지 사유를 줄 단위 JSON으로 기록한다."""
    import cv2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video', help='이동 방향의 카메라로 촬영한 영상')
    parser.add_argument('--direction', choices=('forward', 'reverse'), required=True)
    parser.add_argument('--start-sec', type=float, default=0.)
    parser.add_argument('--duration-sec', type=float, default=1.)
    parser.add_argument('--near-x', type=float, default=.5)
    parser.add_argument('--far-x', type=float, default=.5)
    parser.add_argument('--assume-clear-for-replay', action='store_true',
                        help='저장 영상 실험에서만 가상의 장애물 없음 관측을 입력한다')
    args = parser.parse_args()
    request = JogRequest(args.direction, args.start_sec, args.duration_sec)
    calibration = LineCalibration(args.near_x, args.far_x)
    video = cv2.VideoCapture(args.video)
    try:
        fps = video.get(cv2.CAP_PROP_FPS)
        if not video.isOpened() or not isfinite(fps) or fps <= 0:
            parser.error('영상을 열거나 영상 FPS를 읽을 수 없습니다.')
        frame = 0
        while True:
            ok, bgr = video.read()
            if not ok:
                if frame == 0:
                    parser.error('영상에서 프레임을 읽을 수 없습니다.')
                break
            now = frame / fps
            decision = evaluate_jog(
                request, now_sec=now, image_stamp_sec=now,
                image_direction=args.direction, rgb=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),
                calibration=calibration, obstacle_clear=args.assume_clear_for_replay,
                obstacle_stamp_sec=now)
            print(json.dumps({'frame': frame, 'time_sec': now,
                              'speed_mps': decision.speed_mps, 'reason': decision.reason}))
            frame += 1
    finally:
        video.release()


if __name__ == '__main__':
    main()
