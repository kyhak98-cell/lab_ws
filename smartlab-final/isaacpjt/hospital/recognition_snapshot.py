"""One confirmed Vision frame + its own slot results; no additional inference."""
import base64
import json
import cv2

TOPIC = "/smart_lab/specimen/recognition"


def encode_snapshot(result, preview):
    states = [slot["state"] for slot in result["slots"]]
    if len(states) != 12 or any(s not in ("RED", "BLUE", "EMPTY") for s in states):
        raise ValueError("Expected 12 confirmed slots")
    red, blue = states.count("RED"), states.count("BLUE")
    image = preview.copy()
    # Neutral background keeps the existing detection overlay readable.
    cv2.rectangle(image, (8, 8), (310, 48), (245, 245, 245), -1)
    cv2.putText(image, f"RED: {red}", (18, 36), cv2.FONT_HERSHEY_SIMPLEX, .75, (0, 0, 190), 2)
    cv2.putText(image, f"BLUE: {blue}", (160, 36), cv2.FONT_HERSHEY_SIMPLEX, .75, (190, 70, 0), 2)
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return json.dumps(dict(id=result["id"], phase="stopped", slots=states,
                           red_count=red, blue_count=blue,
                           image_b64=base64.b64encode(encoded.tobytes()).decode("ascii")),
                      separators=(",", ":"))
