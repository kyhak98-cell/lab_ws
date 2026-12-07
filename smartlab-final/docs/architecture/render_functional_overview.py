"""Render the six-step functional overview and its stage descriptions."""
from functools import lru_cache
from pathlib import Path
import subprocess
from PIL import Image, ImageDraw, ImageFont

font_path, font_index = subprocess.check_output(
    ["fc-match", "-f", "%{file} %{index}", "Noto Sans CJK KR"], text=True
).rsplit(" ", 1)
image = Image.new("RGB", (1600, 930), "#f8f8f3")
draw = ImageDraw.Draw(image)
ink, accent, muted = "#183138", "#245e52", "#445f65"

@lru_cache(None)
def font(size):
    return ImageFont.truetype(font_path, size, index=int(font_index))

def text(x, y, value, size, color=ink, anchor="lm"):
    draw.text((x, y), value, font=font(size), fill=color, anchor=anchor)

def box(x, y, width, height, color):
    draw.rounded_rectangle((x, y, x+width, y+height), radius=17, fill=color)

stages = [
    ("분류", "분류실 로봇팔", (
        "카메라가 컨베이어 위 랙의 위치와 튜브의",
        "색상을 확인합니다. 로봇팔이 빨강·파랑",
        "튜브를 집어 책상 위 랙에 색상별로 담습니다.")),
    ("AMR 적재", "분류실 로봇팔", (
        "빨강 튜브 12개가 담긴 랙을 확인합니다.",
        "카메라로 운반 로봇의 쟁반 위치를 찾고,",
        "로봇팔이 완성된 랙을 쟁반 위에 올립니다.")),
    ("운반", "AMR", (
        "운반 로봇이 장애물을 피해 검사실 1로",
        "이동합니다. 정차 후 로봇팔이 튜브를 모두",
        "꺼내면, 운반 로봇은 검사가 진행되는 동안 복귀합니다.")),
    ("튜브 검사", "검사실 1", (
        "튜브를 검사 장치에 옮기고 캡을 분리합니다.",
        "검사가 끝나면 각 슬롯에 시연용 결과를",
        "기록하고 튜브 캡을 다시 씌웁니다.")),
    ("바코드 확인", "검사실 1 · 스캐너", (
        "스캐너에서 튜브를 회전시키고 라벨의 QR ID를",
        "판독합니다. 원래 검사 슬롯의 결과와 ID를",
        "묶어 PC2로 보내고, PC2가 DB에 저장합니다.")),
    ("배치 완료", "검사실 1 · 로봇팔", (
        "카메라로 빈 랙을 확인하고 튜브를 배치합니다.",
        "로봇팔이 다음 작업 준비 자세로 돌아오고",
        "AMR 복귀까지 확인하면 작업이 끝납니다.")),
]
text(52, 60, "검체 이송·검사 기능 흐름도", 47)
text(54, 115, "빨강 검체 12개를 한 배치로 처리하는 과정", 23, muted)

for j, (name, _, _) in enumerate(stages):
    x = 52+j*253
    box(x, 160, 231, 85, "#e5f0e9")
    text(x+115, 183, f"{j+1:02}", 18, accent, "mm")
    text(x+115, 216, name, 29, ink, "mm")
    if j < 5:
        draw.line((x+233,202,x+250,202), fill=accent, width=3)
        draw.polygon([(x+250,202),(x+242,197),(x+242,207)], fill=accent)

text(54, 290, "기능별 설명", 28, accent)
for j, (name, owner, lines) in enumerate(stages):
    x, y = 52+(j%3)*505, 322+(j//3)*246
    box(x,y,486,222,"white")
    text(x+20,y+32,f"{j+1:02}  {name}",26,accent)
    text(x+20,y+71,owner,18,muted)
    for k, value in enumerate(lines):
        if draw.textlength(value,font=font(18)) > 445:
            raise ValueError(f"Description exceeds card: {value}")
        text(x+20,y+112+k*31,value,18)
box(52,824,1496,66,"#e5f0e9")
text(73,857,"PC2 · 웹 대시보드",23,accent)
text(285,857,"검사 결과, 공정 진행 상황, AMR 위치와 이동 경로를 확인합니다.",22,muted)
image.save(Path(__file__).with_name("functional_flowchart_overview.png"))
