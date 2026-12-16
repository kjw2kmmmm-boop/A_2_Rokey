"""
Google Colab (또는 별도 학습용 GPU 환경)에서 실행하는 YOLO11n-seg 학습 및 ONNX 변환 스크립트.

주의:
- 팀원들의 ROS 2 Jazzy 시스템(numpy 1.26 / OpenCV 4.6)을 보호하기 위해,
  이 파일은 Google Colab에 업로드해 실행하고 결과물인 `best.onnx`만 가져온다.
"""
import argparse
from pathlib import Path
import shutil


def main() -> None:
    """YOLO11n-seg 모델을 학습하고 OpenCV DNN 호환 ONNX(opset 12)로 내보낸다."""
    parser = argparse.ArgumentParser(description='Train YOLO11n-seg and export ONNX (opset 12)')
    parser.add_argument('--data', required=True, help='dataset.yaml 경로')
    parser.add_argument('--epochs', type=int, default=50, help='학습 에폭 수')
    parser.add_argument('--imgsz', type=int, default=640, help='입력 이미지 크기')
    parser.add_argument('--batch', type=int, default=16, help='배치 크기')
    parser.add_argument('--out', default='best.onnx', help='최종 복사할 ONNX 파일 경로')
    args = parser.parse_args()

    from ultralytics import YOLO  # type: ignore

    model = YOLO('yolo11n-seg.pt')
    results = model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        hsv_v=0.35,
        degrees=10.0,
        mosaic=0.5,
    )

    best_pt = Path(results.save_dir) / 'weights' / 'best.pt'
    best_model = YOLO(str(best_pt))
    exported_path = best_model.export(
        format='onnx',
        imgsz=args.imgsz,
        opset=12,
        simplify=True,
        dynamic=False,
    )
    shutil.copy2(exported_path, args.out)
    print(f'[완료] ONNX 모델 저장 완료: {args.out}')


if __name__ == '__main__':
    main()
