"""Build and round-trip verify QR labels with five synthetic patient fields."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
CASES = {
    "Tube_1_1": {"name": "TEST_A", "age": 29, "sex": "F", "patient_id": "P001", "test_type": "A"},
    "Tube_2_2": {"name": "TEST_B", "age": 44, "sex": "M", "patient_id": "P002", "test_type": "B"},
    "Tube_3_4": {"name": "TEST_C", "age": 61, "sex": "F", "patient_id": "P003", "test_type": "A"},
}
KOREAN_NAMES = ("김하늘", "이바다", "박가람")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--korean", action="store_true")
    args = parser.parse_args()
    folder = HERE / ("QR_텍스처_한글" if args.korean else "QR_텍스처_압축형")
    folder.mkdir(exist_ok=True)
    params = cv2.QRCodeEncoder_Params()
    params.mode = (cv2.QRCodeEncoder_MODE_BYTE if args.korean
                   else cv2.QRCodeEncoder_MODE_ALPHANUMERIC)
    params.correction_level = cv2.QRCodeEncoder_CORRECT_LEVEL_M
    encoder = cv2.QRCodeEncoder_create(params)
    detector = cv2.QRCodeDetector()
    truth = {}
    for index, (slot, data) in enumerate(CASES.items()):
        name = KOREAN_NAMES[index] if args.korean else data["name"].replace("_", " ")
        data = {**data, "name": name}
        values = [str(value) for value in data.values()]
        payload = "/".join(values)
        qr = encoder.encode(payload)
        y, x = np.where(qr == 0)
        code = qr[y.min():y.max() + 1, x.min():x.max() + 1]
        padded = cv2.copyMakeBorder(code, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        texture = cv2.resize(padded, None, fx=12, fy=12, interpolation=cv2.INTER_NEAREST)
        path = folder / f"{data['patient_id']}.png"
        if not cv2.imwrite(str(path), texture):
            raise OSError(f"Could not save {path}")
        decoded, _, _ = detector.detectAndDecode(cv2.imread(str(path)))
        if decoded != payload or decoded.split("/") != values:
            raise RuntimeError(f"Could not round-trip verify {path}")
        truth[slot] = {"fields": data, "payload": payload, "modules": int(code.shape[0]),
                       "quiet_zone_modules": 4, "texture": path.name}
        print(f"{slot}: {decoded}, {code.shape[0]} modules")
    truth_name = "qr_truth_korean.json" if args.korean else "qr_truth_compact.json"
    (HERE / truth_name).write_text(json.dumps(truth, ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
