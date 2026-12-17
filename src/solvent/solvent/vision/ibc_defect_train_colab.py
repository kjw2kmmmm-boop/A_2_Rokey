"""
IBC 탱크 외관 불량 3종(황변·표면 오염·찌그러짐) 합성 데이터셋용 Colab YOLO11n-seg 학습 스크립트.

클래스 구성 (dataset.yaml 기준):
  0: yellowing  (황변/노후 변색)
  1: stain      (표면 액체·오염 묻음)
  2: dent       (벽면 찌그러짐/파손)

Colab 실행 예시:
  !pip install -q ultralytics onnx onnxslim
  !unzip -q /content/ibc_defect_dataset.zip -d /content/ibc_defect_dataset
  !python /content/ibc_defect_train_colab.py --data /content/ibc_defect_dataset/dataset.yaml
"""
import argparse
from pathlib import Path
import shutil


def main() -> None:
    """3클래스 IBC 불량 세그멘테이션 모델을 학습하고 ONNX(opset 12)로 내보낸다."""
    parser = argparse.ArgumentParser(description='Train YOLO11n-seg for IBC Tank Defects')
    parser.add_argument('--data', required=True, help='dataset.yaml 경로')
    parser.add_argument('--epochs', type=int, default=60, help='학습 에폭 수')
    parser.add_argument('--imgsz', type=int, default=640, help='입력 이미지 크기')
    parser.add_argument('--batch', type=int, default=16, help='배치 크기')
    parser.add_argument('--out', default='ibc_defect_best.onnx', help='출력 ONNX 파일명')
    args = parser.parse_args()

    from ultralytics import YOLO  # type: ignore

    model = YOLO('yolo11n-seg.pt')
    results = model.train(
        data=args.data,
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        hsv_h=0.015,     # 황변(yellowing) 색상 구분을 보존하기 위해 색조(Hue) 변형은 작게 제한
        hsv_s=0.25,
        hsv_v=0.30,
        degrees=12.0,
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
    print(f'[완료] IBC 불량 검사 ONNX 모델 저장 완료: {args.out}')


if __name__ == '__main__':
    main()
