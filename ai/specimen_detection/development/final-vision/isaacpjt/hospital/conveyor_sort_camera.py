"""Shared calibration and collection window for the conveyor pickup camera."""

WIDTH = 1280
HEIGHT = 720
SPAN = 1.40
CENTER = (1.60, 3.00)
TABLE_CENTER = (2.57, 3.00)
LAB_A_OUTPUT_RACKS = {"LabA_3": (13.02, 5.08), "LabA_4": (13.02, 5.27)}
# Center the overhead view between the two upper, chamfered racks.
LAB_A_OUTPUT_CENTER = tuple(
    (a + b) / 2 for a, b in zip(LAB_A_OUTPUT_RACKS["LabA_3"], LAB_A_OUTPUT_RACKS["LabA_4"])
)
LAB_A_OUTPUT_SPAN = .36
LAB_A_OUTPUT_TOPIC = "/hospital/cctv/lab_a_output"
PICKUP_Y_MAX = 3.23
PICKUP_Y_MIN = 2.85


def world(pixel, center=CENTER, span=SPAN):
    u, v = pixel
    return (center[0] - (v - HEIGHT / 2) * span / WIDTH,
            center[1] - (u - WIDTH / 2) * span / WIDTH)
