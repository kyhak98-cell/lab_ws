"""Decode the QR printed on each simulated tube label texture."""
import json
import sys

import cv2


if __name__ == "__main__":
    reader = cv2.QRCodeDetector()
    print(json.dumps([reader.detectAndDecode(cv2.imread(path))[0] for path in sys.argv[1:]]))
