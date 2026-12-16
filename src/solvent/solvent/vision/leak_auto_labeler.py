"""
Isaac Sim / 고정 CCTV 영상에서 YOLO11-seg 학습용 폴리곤 라벨(.txt)과 dataset.zip을 자동 생성한다.

역할:
- 카메라별 기준 배경 이미지(reference/<cam>.png)와 누출 이미지를 비교해 이진 마스크를 추출한다.
- 외곽선(contour)을 다각형 근사하여 `0 x1 y1 x2 y2 ...` (0~1 정규화) 라벨을 생성한다.
- 정상/로봇 이동 사진(normal/<cam>/*.png)은 빈 `.txt` 라벨로 병합해 오탐 방지 샘플로 활용한다.
"""
import argparse
from pathlib import Path
import shutil
from typing import Dict, List, Tuple
import zipfile

import cv2
import numpy as np
from solvent.vision.leak_yolo_segmentor import LabColorFallbackSegmentor


def mask_to_yolo_polygons(
    mask_uint8: np.ndarray,
    class_id: int = 0,
    min_contour_area_px: float = 40.0,
    approx_eps_ratio: float = 0.006,
) -> List[str]:
    """이진 마스크(0/255)에서 YOLO-seg 정규화 폴리곤 문자열 목록을 생성한다."""
    height, width = mask_uint8.shape[:2]
    if height <= 0 or width <= 0:
        return []

    contours, _ = cv2.findContours(mask_uint8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    lines: List[str] = []

    for cnt in contours:
        if cv2.contourArea(cnt) < min_contour_area_px:
            continue
        peri = cv2.arcLength(cnt, closed=True)
        approx = cv2.approxPolyDP(cnt, approx_eps_ratio * peri, closed=True)
        pts = approx.reshape(-1, 2)
        if len(pts) < 3:
            continue

        coords: List[str] = []
        for px, py in pts:
            nx = min(1.0, max(0.0, float(px) / float(width)))
            ny = min(1.0, max(0.0, float(py) / float(height)))
            coords.append(f'{nx:.6f} {ny:.6f}')
        lines.append(f'{class_id} ' + ' '.join(coords))

    return lines


def build_yolo_seg_dataset(
    reference_image_path: str,
    raw_images_dir: str,
    output_dataset_dir: str,
    val_ratio: float = 0.2,
    color_diff_threshold: float = 16.0,
) -> Tuple[int, int]:
    """단일 카메라 이미지 폴더를 읽어 train/val 분할된 YOLO-seg 데이터셋을 생성한다."""
    ref_bgr = cv2.imread(reference_image_path)
    if ref_bgr is None:
        raise FileNotFoundError(f'기준 배경 이미지를 읽을 수 없습니다: {reference_image_path}')

    segmentor = LabColorFallbackSegmentor(color_diff_threshold=color_diff_threshold)
    segmentor.set_reference(ref_bgr)

    raw_dir = Path(raw_images_dir)
    image_paths = sorted(
        p for p in raw_dir.iterdir() if p.suffix.lower() in {'.png', '.jpg', '.jpeg'}
    )
    if not image_paths:
        raise ValueError(f'이미지가 없습니다: {raw_dir}')

    out_root = Path(output_dataset_dir)
    for split in ('train', 'val'):
        (out_root / 'images' / split).mkdir(parents=True, exist_ok=True)
        (out_root / 'labels' / split).mkdir(parents=True, exist_ok=True)

    val_every = max(2, int(round(1.0 / max(val_ratio, 0.05))))
    train_count = 0
    val_count = 0

    for idx, img_path in enumerate(image_paths):
        bgr = cv2.imread(str(img_path))
        if bgr is None:
            continue
        seg = segmentor.predict(bgr)
        poly_lines = mask_to_yolo_polygons(seg.mask, class_id=0)

        split = 'val' if (idx % val_every == 0) else 'train'
        if split == 'val':
            val_count += 1
        else:
            train_count += 1

        dst_img = out_root / 'images' / split / img_path.name
        dst_lbl = out_root / 'labels' / split / f'{img_path.stem}.txt'
        shutil.copy2(img_path, dst_img)
        dst_lbl.write_text(
            '\n'.join(poly_lines) + ('\n' if poly_lines else ''), encoding='utf-8'
        )

    yaml_text = (
        f'path: {out_root.resolve()}\n'
        'train: images/train\n'
        'val: images/val\n'
        'names:\n'
        '  0: liquid_leak\n'
    )
    (out_root / 'dataset.yaml').write_text(yaml_text, encoding='utf-8')
    return train_count, val_count


def build_multicam_dataset_and_zip(
    raw_root: Path,
    dataset_dir: Path,
    preview_dir: Path,
    zip_path: Path,
    color_diff_threshold: float = 16.0,
    val_ratio: float = 0.2,
    max_previews: int = 16,
) -> Dict[str, int]:
    """카메라별 배경을 매칭해 YOLO-seg 데이터셋, 검수 프리뷰, dataset.zip을 생성한다."""
    ref_dir = raw_root / 'reference'
    leak_dir = raw_root / 'leak'
    normal_dir = raw_root / 'normal'

    if not ref_dir.is_dir():
        raise FileNotFoundError(f'기준 배경 폴더가 없습니다: {ref_dir}')
    if not leak_dir.is_dir():
        raise FileNotFoundError(f'누출 사진 폴더가 없습니다: {leak_dir}')

    if dataset_dir.exists():
        shutil.rmtree(dataset_dir)
    if preview_dir.exists():
        shutil.rmtree(preview_dir)

    for split in ('train', 'val'):
        (dataset_dir / 'images' / split).mkdir(parents=True, exist_ok=True)
        (dataset_dir / 'labels' / split).mkdir(parents=True, exist_ok=True)
    preview_dir.mkdir(parents=True, exist_ok=True)

    segmentors: Dict[str, LabColorFallbackSegmentor] = {}
    for ref_img_path in sorted(ref_dir.glob('*.png')):
        cam_id = ref_img_path.stem
        ref_bgr = cv2.imread(str(ref_img_path))
        if ref_bgr is None:
            continue
        seg = LabColorFallbackSegmentor(
            color_diff_threshold=color_diff_threshold, min_component_px=25
        )
        seg.set_reference(ref_bgr)
        segmentors[cam_id] = seg

    if not segmentors:
        raise ValueError(f'{ref_dir} 안에 유효한 카메라 기준 PNG 파일이 없습니다.')

    samples: List[Tuple[Path, str, bool]] = []
    for cam_id in sorted(segmentors.keys()):
        cam_leak_dir = leak_dir / cam_id
        if cam_leak_dir.is_dir():
            for p in sorted(cam_leak_dir.glob('*.png')):
                samples.append((p, cam_id, True))
        cam_norm_dir = normal_dir / cam_id
        if cam_norm_dir.is_dir():
            for p in sorted(cam_norm_dir.glob('*.png')):
                samples.append((p, cam_id, False))

    if not samples:
        raise ValueError('처리할 leak/normal 이미지가 한 장도 없습니다.')

    val_every = max(2, int(round(1.0 / max(val_ratio, 0.05))))
    stats = {'train': 0, 'val': 0, 'positive_leak': 0, 'negative_empty': 0, 'previews': 0}

    for idx, (img_path, cam_id, is_leak_mode) in enumerate(samples):
        bgr = cv2.imread(str(img_path))
        if bgr is None:
            continue

        poly_lines: List[str] = []
        mask = np.zeros(bgr.shape[:2], dtype=np.uint8)
        if is_leak_mode:
            seg_res = segmentors[cam_id].predict(bgr)
            mask = seg_res.mask
            poly_lines = mask_to_yolo_polygons(mask, class_id=0)

        if poly_lines:
            stats['positive_leak'] += 1
        else:
            stats['negative_empty'] += 1

        split = 'val' if (idx % val_every == 0) else 'train'
        stats[split] += 1

        prefix = 'leak' if is_leak_mode else 'norm'
        unique_stem = f'{prefix}_{img_path.stem}'
        dst_img = dataset_dir / 'images' / split / f'{unique_stem}.png'
        dst_lbl = dataset_dir / 'labels' / split / f'{unique_stem}.txt'

        shutil.copy2(img_path, dst_img)
        dst_lbl.write_text(
            '\n'.join(poly_lines) + ('\n' if poly_lines else ''), encoding='utf-8'
        )

        if poly_lines and stats['previews'] < max_previews:
            vis = bgr.copy()
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(vis, contours, -1, (0, 255, 0), 2)
            cv2.imwrite(str(preview_dir / f'preview_{unique_stem}.jpg'), vis)
            stats['previews'] += 1

    yaml_text = (
        'path: /content/dataset\n'
        'train: images/train\n'
        'val: images/val\n'
        'names:\n'
        '  0: liquid_leak\n'
    )
    (dataset_dir / 'dataset.yaml').write_text(yaml_text, encoding='utf-8')

    if zip_path.exists():
        zip_path.unlink()
    with zipfile.ZipFile(zip_path, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        for file_path in sorted(dataset_dir.rglob('*')):
            if file_path.is_file():
                zf.write(file_path, arcname=file_path.relative_to(dataset_dir))

    return stats


def main() -> None:
    """커맨드라인에서 다중 카메라 자동 라벨링 및 dataset.zip 압축을 실행한다."""
    default_out = Path.home() / 'ai_leak_dataset'
    parser = argparse.ArgumentParser(description='다중 카메라 자동 라벨링 및 Colab용 zip 생성기')
    parser.add_argument(
        '--raw-dir', default=str(default_out / 'raw_data'), help='원본 캡처 폴더'
    )
    parser.add_argument(
        '--work-dir', default=str(default_out), help='dataset.zip을 저장할 작업 폴더'
    )
    parser.add_argument('--threshold', type=float, default=16.0, help='Lab 색 차이 기준')
    args = parser.parse_args()

    work_dir = Path(args.work_dir)
    raw_root = Path(args.raw_dir)
    dataset_dir = work_dir / 'dataset'
    preview_dir = work_dir / 'dataset_preview'
    zip_path = work_dir / 'dataset.zip'

    stats = build_multicam_dataset_and_zip(
        raw_root=raw_root,
        dataset_dir=dataset_dir,
        preview_dir=preview_dir,
        zip_path=zip_path,
        color_diff_threshold=args.threshold,
    )
    print(
        f"[완료] train={stats['train']} val={stats['val']} "
        f"leak={stats['positive_leak']} normal={stats['negative_empty']} -> {zip_path}"
    )


if __name__ == '__main__':
    main()
