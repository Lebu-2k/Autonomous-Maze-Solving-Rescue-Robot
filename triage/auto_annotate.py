#!/usr/bin/env python3
"""
auto_annotate.py - promote a folder-of-images dataset to a YOLO detection dataset.
=================================================================================

INPUT (what build_severity_dataset.py already gives you):

    dataset/severity_1/*.jpg     level 1 - minor      - standing / walking
    dataset/severity_2/*.jpg     level 2 - moderate   - sitting upright
    dataset/severity_3/*.jpg     level 3 - serious    - lying down, moving
    dataset/severity_4/*.jpg     level 4 - severe     - lying still
    dataset/severity_5/*.jpg     level 5 - critical   - no movement at all

OUTPUT (what train_yolo.py wants):

    yolo_dataset/images/train/*.jpg   + yolo_dataset/labels/train/*.txt
    yolo_dataset/images/val/*.jpg     + yolo_dataset/labels/val/*.txt
    yolo_dataset/data.yaml
    yolo_dataset/annotation_report.csv     one row per source image
    yolo_dataset/review_multi_person.txt   images you should check by hand

HOW IT WORKS
------------
A COCO-pretrained YOLO model (yolov8n.pt by default) already knows what a
"person" looks like, so we use it purely as a box generator: it says WHERE the
person is, and the folder name says HOW BADLY HURT they are. That is weak /
pseudo labelling, and it is the standard way to avoid hand-drawing thousands of
boxes. It works here because every image contains exactly one thing we care
about, and the folder already carries the label.

TWO THINGS TO BE HONEST ABOUT
-----------------------------
1. MULTI-PERSON IMAGES ARE A LIE. If an image has three people in it, all three
   boxes inherit the same severity, because the folder only carries one label.
   Every such image is listed in review_multi_person.txt - delete them, crop
   them, or relabel them by hand. The default --max-persons 1 keeps only the
   highest-confidence person, which is usually right for single-victim photos.

2. LEVEL 5 IS NOT VISIBLE IN A SINGLE FRAME. "No movement over an extended
   observation window" is a TEMPORAL property. A photo of a motionless person is
   pixel-for-pixel identical to a photo of someone about to move. So
   dataset/severity_5/ will usually be empty, and that is CORRECT: level 5 is
   produced at runtime by the stillness timer in triage_inference_server.py, not
   by the detector. The class is still declared in data.yaml so that class IDs
   stay stable (class 4 == level 5) and the inference code can name it.

   The same caveat partly applies to level 3 vs level 4 ("lying and moving" vs
   "lying still") - a single frame cannot tell them apart either. Expect the
   model to confuse 3 and 4, and let the stillness timer arbitrate at runtime.

USAGE
-----
    python auto_annotate.py                                 # defaults
    python auto_annotate.py --src dataset --out yolo_dataset --val-fraction 0.2
    python auto_annotate.py --max-persons 3 --conf 0.3      # group scenes
    python auto_annotate.py --dry-run                        # report only
"""

from __future__ import annotations

import argparse
import csv
import random
import shutil
import sys
from collections import Counter
from pathlib import Path

# --------------------------------------------------------------------------
# Class table. class_id == severity_level - 1, everywhere in this project.
# Keep this in sync with nothing else: data.yaml is GENERATED from it, and
# triage_inference_server.py reads the names back off the trained model.
# --------------------------------------------------------------------------
SEVERITY_TO_CLASS_ID = {1: 0, 2: 1, 3: 2, 4: 3, 5: 4}
CLASS_NAMES = {
    0: "L1_minor_ambulatory",     # standing / walking       - START green
    1: "L2_moderate_seated",      # sitting upright          - START yellow
    2: "L3_serious_lying_moving", # lying, still responsive  - yellow/red
    3: "L4_severe_lying_still",   # lying, minimal movement  - START red
    4: "L5_critical_no_motion",   # no movement at all       - START black
}

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
COCO_PERSON_CLASS_ID = 0  # "person" in the COCO 80-class vocabulary


# ==========================================================================
# CLI
# ==========================================================================
def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Auto-annotate severity_N/ image folders into YOLO detection format.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--src", type=Path, default=Path("dataset"),
                   help="Folder containing severity_1/ ... severity_5/ subfolders.")
    p.add_argument("--out", type=Path, default=Path("yolo_dataset"),
                   help="Output dataset root (created / overwritten).")
    p.add_argument("--model", default="yolov8n.pt",
                   help="COCO-pretrained detector used ONLY to find people. "
                        "yolov8n is fast; yolov8m/l find more of the awkward "
                        "lying-down poses, and annotation is a one-off cost so "
                        "a bigger model here is usually worth it.")
    p.add_argument("--conf", type=float, default=0.35,
                   help="Confidence threshold for the first annotation pass.")
    p.add_argument("--retry-conf", type=float, default=0.10,
                   help="Second-pass threshold for images where the first pass "
                        "found nobody. People lying down score much lower than "
                        "people standing, so this rescues a lot of level 3/4 "
                        "images. Set equal to --conf to disable.")
    p.add_argument("--iou", type=float, default=0.6, help="NMS IoU threshold.")
    p.add_argument("--imgsz", type=int, default=640, help="Inference size for annotation.")
    p.add_argument("--device", default=None,
                   help="torch device ('cpu', '0', ...). Default: auto-detect.")
    p.add_argument("--batch", type=int, default=16, help="Images per inference batch.")
    p.add_argument("--max-persons", type=int, default=1,
                   help="Keep at most this many person boxes per image, highest "
                        "confidence first. 1 is right for single-victim photos.")
    p.add_argument("--min-box-frac", type=float, default=0.005,
                   help="Drop boxes smaller than this fraction of image area - "
                        "kills background bystanders and detector noise.")
    p.add_argument("--fallback", choices=["skip", "full"], default="skip",
                   help="What to do when NO person is found at all. 'skip' "
                        "excludes the image (listed in the report); 'full' "
                        "labels the whole frame as the box - only sane if your "
                        "victims fill the frame, and it teaches sloppy boxes.")
    p.add_argument("--fallback-margin", type=float, default=0.02,
                   help="Inset for --fallback full, as a fraction of each side.")
    p.add_argument("--val-fraction", type=float, default=0.2,
                   help="Held-out fraction, split per class (stratified).")
    p.add_argument("--seed", type=int, default=0, help="Split RNG seed.")
    p.add_argument("--symlink", action="store_true",
                   help="Symlink images instead of copying (saves disk; breaks "
                        "if you move the source folder).")
    p.add_argument("--overwrite", action="store_true",
                   help="Delete an existing --out directory first.")
    p.add_argument("--dry-run", action="store_true",
                   help="Run detection and print the report, write nothing.")
    return p.parse_args(argv)


# ==========================================================================
# Discovery
# ==========================================================================
def find_severity_dirs(src: Path) -> dict[int, Path]:
    """Map severity level -> folder, for every severity_N folder that exists."""
    found: dict[int, Path] = {}
    for level in sorted(SEVERITY_TO_CLASS_ID):
        candidate = src / f"severity_{level}"
        if candidate.is_dir():
            found[level] = candidate
    return found


def collect_images(folder: Path) -> list[Path]:
    """Every image under a severity folder, recursively, in stable order."""
    return sorted(
        p for p in folder.rglob("*")
        if p.is_file() and not p.name.startswith(".") and p.suffix.lower() in IMAGE_EXTS
    )


def stratified_split(images: list[Path], val_fraction: float, rng: random.Random) -> set[Path]:
    """
    Choose the val images for ONE class. Splitting per class (rather than
    globally) guarantees every severity level is represented in val - with a
    small, imbalanced dataset a global random split can easily hand you a val
    set with zero level-3 images, and then the val mAP for that class is
    meaningless.
    """
    n = len(images)
    if n < 2 or val_fraction <= 0:
        return set()                       # a single image stays in train
    n_val = max(1, round(n * val_fraction))
    n_val = min(n_val, n - 1)              # never empty the train side
    shuffled = images[:]
    rng.shuffle(shuffled)
    return set(shuffled[:n_val])


# ==========================================================================
# Detection
# ==========================================================================
def load_detector(model_name: str):
    """Import ultralytics late so --help works without a torch install."""
    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("ultralytics is not installed. Run: pip install -r requirements.txt")
    try:
        return YOLO(model_name)
    except Exception as exc:  # network failure on first download, bad path, ...
        sys.exit(
            f"Could not load '{model_name}': {exc}\n"
            "If this is a download failure, fetch the weights once on a machine "
            "with internet and pass the local path with --model /path/to/yolov8n.pt"
        )


def _boxes_from_result(result) -> list:
    """Pull (x1, y1, x2, y2, conf, img_h, img_w) tuples out of one YOLO result."""
    img_h, img_w = result.orig_shape
    boxes = []
    if result.boxes is not None and len(result.boxes):
        xyxy = result.boxes.xyxy.cpu().numpy()
        confs = result.boxes.conf.cpu().numpy()
        for (x1, y1, x2, y2), c in zip(xyxy, confs):
            boxes.append((float(x1), float(y1), float(x2), float(y2),
                          float(c), int(img_h), int(img_w)))
    boxes.sort(key=lambda b: b[4], reverse=True)
    return boxes


def detect_people(model, paths: list[Path], args, conf: float) -> dict[Path, list]:
    """
    Run the person detector over a list of images.

    Returns {path: [(x1, y1, x2, y2, conf, img_h, img_w), ...]} with boxes
    already sorted best-first. Images that fail to decode come back with an
    empty list, so one corrupt JPEG cannot kill a 3000-image run.

    Results are matched back to their source by result.path, NOT by position.
    That matters: when a batch contains an unreadable file, ultralytics returns
    FEWER results than inputs, and a positional zip then silently shifts every
    label after it - each image inheriting the next one's boxes. That produces a
    dataset that looks perfectly fine and trains a model that is quietly wrong.
    """
    out: dict[Path, list] = {p: [] for p in paths}

    for start in range(0, len(paths), args.batch):
        chunk = paths[start:start + args.batch]
        try:
            results = list(model.predict(
                source=[str(p) for p in chunk],
                conf=conf,
                iou=args.iou,
                imgsz=args.imgsz,
                device=args.device,
                classes=[COCO_PERSON_CLASS_ID],  # person only, ignore the other 79
                verbose=False,
            ))
        except Exception as exc:
            # A whole batch can fail on a single unreadable file. Retry the
            # chunk image by image so we lose one file instead of sixteen.
            print(f"  [warn] batch failed ({exc}); retrying individually", file=sys.stderr)
            results = []
            for single in chunk:
                try:
                    results.extend(model.predict(
                        source=str(single), conf=conf, iou=args.iou,
                        imgsz=args.imgsz, device=args.device,
                        classes=[COCO_PERSON_CLASS_ID], verbose=False,
                    ))
                except Exception as inner:
                    print(f"  [skip] {single}: {inner}", file=sys.stderr)

        # Index the results by the file they actually came from.
        by_path: dict[str, object] = {}
        for result in results:
            try:
                key = str(Path(result.path).resolve())
            except Exception:
                continue
            by_path.setdefault(key, result)

        matched = 0
        for path in chunk:
            result = by_path.get(str(path.resolve()))
            if result is not None:
                out[path] = _boxes_from_result(result)
                matched += 1

        # Safety net: if a future ultralytics reports paths in some form we
        # cannot match, fall back to positional pairing - but ONLY when the
        # counts line up exactly, which is the one case where position is
        # provably safe. Otherwise leave those images unlabelled rather than
        # guess, and say so loudly.
        if matched == 0 and results:
            if len(results) == len(chunk):
                print("  [warn] could not match results by path; falling back to "
                      "positional pairing (counts agree, so this is safe)",
                      file=sys.stderr)
                for path, result in zip(chunk, results):
                    out[path] = _boxes_from_result(result)
            else:
                print(f"  [warn] {len(results)} result(s) for {len(chunk)} image(s) "
                      f"and none matched by path - treating this batch as "
                      f"undetected rather than risking mislabelled boxes",
                      file=sys.stderr)

        done = min(start + args.batch, len(paths))
        print(f"\r  detected {done}/{len(paths)}", end="", flush=True)
    if paths:
        print()
    return out


def filter_boxes(boxes: list, args) -> list:
    """Drop tiny boxes, then keep the top --max-persons by confidence."""
    kept = []
    for x1, y1, x2, y2, conf, img_h, img_w in boxes:
        box_area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        if box_area <= 0:
            continue
        if box_area / float(img_h * img_w) < args.min_box_frac:
            continue
        kept.append((x1, y1, x2, y2, conf, img_h, img_w))
    return kept[:max(1, args.max_persons)]


def to_yolo_line(class_id: int, x1, y1, x2, y2, img_h, img_w) -> str | None:
    """
    Convert absolute xyxy into YOLO's normalised 'class cx cy w h'.

    Boxes are clamped to the image first: YOLO models routinely predict a box
    that hangs a few pixels off the edge, and an out-of-range coordinate in a
    label file makes ultralytics throw during training.
    """
    x1 = max(0.0, min(float(x1), img_w - 1.0))
    y1 = max(0.0, min(float(y1), img_h - 1.0))
    x2 = max(0.0, min(float(x2), float(img_w)))
    y2 = max(0.0, min(float(y2), float(img_h)))
    bw, bh = x2 - x1, y2 - y1
    if bw < 2.0 or bh < 2.0:          # degenerate after clamping
        return None
    cx = (x1 + x2) / 2.0 / img_w
    cy = (y1 + y2) / 2.0 / img_h
    nw, nh = bw / img_w, bh / img_h
    # Final belt-and-braces clamp so rounding can never emit 1.000001.
    cx, cy = min(max(cx, 0.0), 1.0), min(max(cy, 0.0), 1.0)
    nw, nh = min(max(nw, 0.0), 1.0), min(max(nh, 0.0), 1.0)
    return f"{class_id} {cx:.6f} {cy:.6f} {nw:.6f} {nh:.6f}"


# ==========================================================================
# Output writing
# ==========================================================================
def unique_dest(dest_dir: Path, stem: str, suffix: str, taken: set[str]) -> str:
    """Never let two source images collide on one destination filename."""
    candidate = f"{stem}{suffix}"
    counter = 1
    while candidate in taken or (dest_dir / candidate).exists():
        candidate = f"{stem}_{counter}{suffix}"
        counter += 1
    taken.add(candidate)
    return candidate


def write_data_yaml(out_root: Path, used_class_ids: set[int]) -> Path:
    """
    Always declare all five classes, even the ones with no training images.

    It is tempting to emit only the classes you actually have, but that
    renumbers everything - drop level 5 and suddenly class 4 means something
    else, and the inference server's escalation logic silently points at the
    wrong label. Fixed IDs are worth an unused class slot.
    """
    lines = [
        "# Generated by auto_annotate.py - do not hand-edit, re-run the script.",
        f"path: {out_root.resolve()}",
        "train: images/train",
        "val: images/val",
        "",
        f"nc: {len(CLASS_NAMES)}",
        "names:",
    ]
    for class_id in sorted(CLASS_NAMES):
        marker = "" if class_id in used_class_ids else "   # no training images - see script docstring"
        lines.append(f"  {class_id}: {CLASS_NAMES[class_id]}{marker}")
    path = out_root / "data.yaml"
    path.write_text("\n".join(lines) + "\n")
    return path


# ==========================================================================
# Main
# ==========================================================================
def main(argv=None) -> int:
    args = parse_args(argv)

    if not args.src.is_dir():
        sys.exit(f"--src {args.src} does not exist. Run build_severity_dataset.py first.")

    severity_dirs = find_severity_dirs(args.src)
    if not severity_dirs:
        sys.exit(f"No severity_N folders found under {args.src}.")

    # ---- gather + split -------------------------------------------------
    rng = random.Random(args.seed)
    per_level: dict[int, list[Path]] = {}
    val_set: set[Path] = set()
    for level, folder in severity_dirs.items():
        images = collect_images(folder)
        per_level[level] = images
        val_set |= stratified_split(images, args.val_fraction, rng)

    total = sum(len(v) for v in per_level.values())
    if total == 0:
        sys.exit("Found severity folders but no images inside them.")

    print(f"Source: {args.src.resolve()}")
    for level in sorted(SEVERITY_TO_CLASS_ID):
        count = len(per_level.get(level, []))
        note = ""
        if count == 0:
            note = ("  <- empty. Expected for level 5: it is produced by the "
                    "stillness timer at runtime, not by the detector."
                    if level == 5 else "  <- empty (folder missing or no images)")
        print(f"  severity_{level}: {count:5d} images{note}")
    print(f"  total:      {total:5d} images "
          f"({len(val_set)} val / {total - len(val_set)} train)\n")

    # ---- pass 1: detect at the normal threshold -------------------------
    model = load_detector(args.model)
    all_paths = [p for level in sorted(per_level) for p in per_level[level]]
    print(f"Pass 1: detecting people at conf >= {args.conf} using {args.model}")
    detections = detect_people(model, all_paths, args, args.conf)

    # ---- pass 2: rescue the images where nobody was found ---------------
    # A person lying face-down in rubble scores far lower than a person
    # standing up, so the images we most need (levels 3-5) are exactly the ones
    # pass 1 misses. Re-running just those at a low threshold recovers most.
    empty_paths = [p for p in all_paths if not detections.get(p)]
    if empty_paths and args.retry_conf < args.conf:
        print(f"Pass 2: retrying {len(empty_paths)} image(s) with no detection "
              f"at conf >= {args.retry_conf}")
        rescued = detect_people(model, empty_paths, args, args.retry_conf)
        detections.update(rescued)

    # ---- write ----------------------------------------------------------
    out_root = args.out
    if out_root.exists() and not args.dry_run:
        if args.overwrite:
            shutil.rmtree(out_root)
        else:
            sys.exit(f"{out_root} already exists. Pass --overwrite to replace it.")

    if not args.dry_run:
        for split in ("train", "val"):
            (out_root / "images" / split).mkdir(parents=True, exist_ok=True)
            (out_root / "labels" / split).mkdir(parents=True, exist_ok=True)

    report_rows = []
    multi_person: list[str] = []
    taken_names: dict[str, set[str]] = {"train": set(), "val": set()}
    box_counts: Counter = Counter()
    image_counts: Counter = Counter()
    status_counts: Counter = Counter()

    for level in sorted(per_level):
        class_id = SEVERITY_TO_CLASS_ID[level]
        for src_path in per_level[level]:
            split = "val" if src_path in val_set else "train"
            raw = detections.get(src_path, [])
            boxes = filter_boxes(raw, args)
            status = "ok"

            if not boxes:
                # Nothing survived. Either drop the image or box the whole frame.
                if args.fallback == "full" and raw is not None:
                    # We still need the image dimensions, which only come back
                    # with a detection, so read them off disk instead.
                    dims = _image_size(src_path)
                    if dims is None:
                        status_counts["unreadable"] += 1
                        report_rows.append(_row(src_path, "", "", split, level,
                                                class_id, 0, 0.0, "unreadable"))
                        continue
                    img_w, img_h = dims
                    m = args.fallback_margin
                    boxes = [(img_w * m, img_h * m, img_w * (1 - m), img_h * (1 - m),
                              0.0, img_h, img_w)]
                    status = "fallback_full_frame"
                else:
                    status_counts["no_person"] += 1
                    report_rows.append(_row(src_path, "", "", split, level,
                                            class_id, 0, 0.0, "no_person_skipped"))
                    continue

            if len(raw) > 1:
                multi_person.append(
                    f"{src_path}  ({len(raw)} people detected, "
                    f"{len(boxes)} kept, all labelled severity {level})")

            lines = [
                line for line in (
                    to_yolo_line(class_id, x1, y1, x2, y2, img_h, img_w)
                    for x1, y1, x2, y2, _c, img_h, img_w in boxes
                ) if line is not None
            ]
            if not lines:
                status_counts["degenerate_box"] += 1
                report_rows.append(_row(src_path, "", "", split, level,
                                        class_id, 0, 0.0, "degenerate_box"))
                continue

            # Prefix with the level and the original folder so that two files
            # called "img_1.jpg" from different sources stay distinct.
            stem = f"sev{level}_{src_path.parent.name}_{src_path.stem}"
            filename = unique_dest(out_root / "images" / split, stem,
                                   src_path.suffix.lower(), taken_names[split])
            dest_img = out_root / "images" / split / filename
            dest_lbl = out_root / "labels" / split / (Path(filename).stem + ".txt")

            if not args.dry_run:
                if args.symlink:
                    dest_img.symlink_to(src_path.resolve())
                else:
                    shutil.copy2(src_path, dest_img)
                dest_lbl.write_text("\n".join(lines) + "\n")

            max_conf = max((b[4] for b in boxes), default=0.0)
            box_counts[class_id] += len(lines)
            image_counts[class_id] += 1
            status_counts[status] += 1
            report_rows.append(_row(src_path, dest_img, dest_lbl, split, level,
                                    class_id, len(lines), max_conf, status))

    # ---- reports --------------------------------------------------------
    if not args.dry_run:
        yaml_path = write_data_yaml(out_root, set(image_counts))
        with (out_root / "annotation_report.csv").open("w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=list(report_rows[0].keys()))
            writer.writeheader()
            writer.writerows(report_rows)
        if multi_person:
            (out_root / "review_multi_person.txt").write_text(
                "These images contain more than one detected person. The folder\n"
                "only carries ONE severity label, so every box in them inherits\n"
                "the same level - which is wrong unless all the people really\n"
                "are in the same state. Fix or delete them.\n\n"
                + "\n".join(multi_person) + "\n")

    # ---- summary --------------------------------------------------------
    print("\n" + "=" * 68)
    print("ANNOTATION SUMMARY" + ("  (DRY RUN - nothing written)" if args.dry_run else ""))
    print("=" * 68)
    for class_id in sorted(CLASS_NAMES):
        print(f"  class {class_id} (level {class_id + 1}) "
              f"{CLASS_NAMES[class_id]:<26} "
              f"{image_counts[class_id]:5d} images, {box_counts[class_id]:5d} boxes")
    written = sum(image_counts.values())
    print(f"\n  written: {written}/{total} images")
    for key, count in sorted(status_counts.items()):
        if key != "ok":
            print(f"  {key}: {count}")

    if status_counts["no_person"]:
        print(f"\n  {status_counts['no_person']} image(s) had no detectable person and "
              f"were skipped.\n  Options: lower --retry-conf, use a bigger --model "
              f"(yolov8m.pt / yolov8l.pt),\n  or use --fallback full if your victims "
              f"fill the frame. See annotation_report.csv.")

    if multi_person:
        print(f"\n  {len(multi_person)} image(s) contained multiple people - "
              f"see review_multi_person.txt")

    # Class imbalance is the single most common reason one of these models
    # "works" in the demo and then calls everybody level 1.
    counts = [image_counts[c] for c in sorted(CLASS_NAMES) if image_counts[c] > 0]
    if counts and max(counts) > 5 * min(counts):
        print(f"\n  [warning] class imbalance {min(counts)}:{max(counts)}. The model "
              f"will be biased\n  toward the big class. Collect more of the small "
              f"ones, or the demo will\n  look fine on paper and mis-triage in the "
              f"maze.")
    if image_counts[4] == 0:
        print("\n  [note] no level-5 training images, as expected. Level 5 is raised "
              "at runtime\n  by the stillness timer in triage_inference_server.py.")

    if not args.dry_run:
        print(f"\n  data.yaml: {yaml_path}")
        print(f"  next: python train_yolo.py --data {yaml_path}")
    return 0


def _row(src, dest_img, dest_lbl, split, level, class_id, n_boxes, max_conf, status):
    return {
        "source_image": str(src),
        "dest_image": str(dest_img),
        "label_file": str(dest_lbl),
        "split": split,
        "severity": level,
        "class_id": class_id,
        "n_boxes": n_boxes,
        "max_conf": round(float(max_conf), 4),
        "status": status,
    }


def _image_size(path: Path):
    """(width, height) without a full decode; None if the file is unreadable."""
    try:
        from PIL import Image
        with Image.open(path) as img:
            return img.size
    except Exception:
        pass
    try:
        import cv2
        img = cv2.imread(str(path))
        if img is None:
            return None
        return img.shape[1], img.shape[0]
    except Exception:
        return None


if __name__ == "__main__":
    raise SystemExit(main())
