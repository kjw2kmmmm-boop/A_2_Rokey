import random
from pathlib import Path
import cv2
import numpy as np

DATASET_DIR = Path("/home/rokey/Desktop/A_2_Rokey/yolo_spill_dataset_2000")
OUT_DIR = DATASET_DIR / "qa_check"
OUT_DIR.mkdir(exist_ok=True)

def check_split(split):
    img_dir = DATASET_DIR / "images" / split
    lbl_dir = DATASET_DIR / "labels" / split
    imgs = sorted(img_dir.glob("*.jpg"))

    total = len(imgs)
    missing_lbl = 0
    empty_lbl = 0
    corrupt_lines = 0
    poly_counts = []
    pos_samples = []
    empty_samples = []

    for img_path in imgs:
        lbl_path = lbl_dir / f"{img_path.stem}.txt"
        if not lbl_path.exists():
            missing_lbl += 1
            continue

        text = lbl_path.read_text(encoding="utf-8").strip()
        if not text:
            empty_lbl += 1
            empty_samples.append((img_path, []))
            continue

        polys = []
        for line in text.splitlines():
            parts = line.strip().split()
            # YOLO-seg 최소 조건: class(1) + 점 3개(6) = 7개 이상, 홀수 개수
            if len(parts) < 7 or len(parts) % 2 == 0:
                corrupt_lines += 1
                continue
            coords = [float(x) for x in parts[1:]]
            if any(c < 0.0 or c > 1.0 for c in coords):
                corrupt_lines += 1
                continue
            pts = np.array(coords, dtype=np.float32).reshape(-1, 2)
            polys.append(pts)

        if polys:
            poly_counts.append(len(polys))
            pos_samples.append((img_path, polys))
        else:
            empty_lbl += 1
            empty_samples.append((img_path, []))

    pos_cnt = len(pos_samples)
    print(f"[{split.upper()}] 총 {total}장 | 유출 있음: {pos_cnt}장 ({pos_cnt/max(1,total)*100:.1f}%) | "
          f"빈 라벨: {empty_lbl}장 ({empty_lbl/max(1,total)*100:.1f}%) | "
          f"라벨누락: {missing_lbl} | 좌표오류: {corrupt_lines}")
    if poly_counts:
        print(f"       -> 유출 이미지당 평균 폴리곤 수: {np.mean(poly_counts):.2f}개 (최대 {max(poly_counts)}개)")
    return pos_samples, empty_samples

def make_grid(samples, out_path, grid_size=4, thumb=320):
    chosen = random.sample(samples, min(len(samples), grid_size * grid_size))
    canvas = np.zeros((grid_size * thumb, grid_size * thumb, 3), dtype=np.uint8)

    for idx, (img_path, polys) in enumerate(chosen):
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        h, w = img.shape[:2]
        for pts in polys:
            px = np.column_stack((pts[:, 0] * w, pts[:, 1] * h)).astype(np.int32)
            cv2.polylines(img, [px], isClosed=True, color=(0, 255, 0), thickness=2)

        img = cv2.resize(img, (thumb, thumb))
        cv2.putText(img, f"{img_path.stem} ({len(polys)})", (6, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
        r, c = divmod(idx, grid_size)
        canvas[r*thumb:(r+1)*thumb, c*thumb:(c+1)*thumb] = img

    cv2.imwrite(str(out_path), canvas)
    print(f" -> 검수 격자 저장 완료: {out_path}")

train_pos, train_empty = check_split("train")
val_pos, val_empty = check_split("val")

# 눈으로 30초 컷 검수할 4x4 격자 이미지 3장 생성
make_grid(train_pos, OUT_DIR / "qa_train_spills_16.jpg")
make_grid(val_pos, OUT_DIR / "qa_val_spills_16.jpg")
make_grid(train_empty, OUT_DIR / "qa_empty_check_16.jpg")
