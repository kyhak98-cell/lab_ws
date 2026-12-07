"""Draw the six-step functional flow in responsibility lanes."""
from functools import lru_cache
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import math
import subprocess

path, index = subprocess.check_output(
    ["fc-match", "-f", "%{file} %{index}", "Noto Sans CJK KR"], text=True
).rsplit(" ", 1)
im = Image.new("RGB", (1720, 940), "white")
d = ImageDraw.Draw(im)
ink = "#203445"
main, parallel, data = "#395469", "#89652f", "#237763"

@lru_cache(None)
def font(n):
    return ImageFont.truetype(path, n, index=int(index))

def text(x, y, s, n, color=ink, anchor="lm"):
    d.text((x,y), s, font=font(n), fill=color, anchor=anchor)

def arrow(points, color=main):
    d.line(points, fill=color, width=4, joint="curve")
    (px,py),(x,y) = points[-2:]
    a = math.atan2(y-py,x-px)
    d.polygon([(x,y),*((x-12*math.cos(a+v),y-12*math.sin(a+v)) for v in (-.45,.45))],fill=color)

text(44,53,"검체 이송·검사 기능 흐름도",44)
text(46,103,"빨강 검체 12개 · 한 배치",22,"#4f6979")
columns = [190 + i*246 for i in range(6)]
for i,(x,name) in enumerate(zip(columns,["분류","AMR 적재","운반","튜브 검사","바코드 확인","배치 완료"])):
    d.rounded_rectangle((x+12,137,x+228,188),12,fill="#edf3f7")
    text(x+120,163,f"{i+1:02}  {name}",23,main,"mm")
    if i < 5:
        arrow([(x+231,163),(x+253,163)])

lanes = [
    (210, 316, "객체 인식", "#297379", "#e9f5f4"),
    (320, 426, "분류실 로봇팔", "#355c83", "#edf3fb"),
    (430, 536, "AMR", "#8a653a", "#fbf4e9"),
    (540, 692, "검사실 1", "#615180", "#f4f0f8"),
    (696, 816, "PC2 웹 관제", "#256954", "#edf6f0"),
]
for top,bottom,label,accent,fill in lanes:
    d.rectangle((45,top,1695,bottom),fill=fill)
    d.rectangle((45,top,187,bottom),fill=accent)
    text(116,(top+bottom)//2,label,19,"white","mm")

def card(col, y, title, detail, lane):
    x = columns[col]+13
    color = lanes[lane][3]
    d.rounded_rectangle((x,y,x+216,y+68),10,fill="white",outline=color,width=2)
    text(x+108,y+21,title,21,ink,"mm")
    text(x+108,y+47,detail,15,"#496274","mm")
    return x, y, x+216, y+68

card(0,229,"컨베이어 촬영","튜브 색상 · 슬롯 좌표",0)
card(1,229,"랙·AMR 쟁반 촬영","빨강 12개 · 쟁반 위치",0)
card(3,229,"도착한 랙 촬영","랙 중심 · 회전각",0)
card(5,229,"빈 랙 촬영","빈 슬롯 12개 · 랙 위치",0)

card(0,339,"색상별 분류","컨베이어 → 책상 위 랙",1)
card(1,339,"검체 랙 적재","책상 위 랙 → AMR 쟁반",1)
card(2,448,"검사실 1 도착","장애물을 피해 운반",2)
card(4,448,"Room으로 복귀","튜브 인출 후 출발",2)
card(3,575,"검사하고 결과 저장","튜브 인출 · 캡 분리·체결",3)
card(4,575,"QR ID와 검사 결과 결합","튜브 회전 · 라벨 판독",3)
card(5,575,"빈 랙에 배치","위치 맞춤 · 팔 준비 완료",3)
card(4,720,"검사 결과를 DB에 저장","웹 화면에 결과 표시",4)

vision = "#267982"
for x in (311,557):
    arrow([(x,298),(x,337)],vision)
arrow([(1050,298),(1050,573)],vision)
arrow([(1541,298),(1541,573)],vision)
arrow([(422,373),(446,373)])
arrow([(668,373),(678,373),(678,482),(692,482)])
arrow([(914,482),(922,482),(922,609),(938,609)])
arrow([(1160,609),(1184,609)])
arrow([(1406,609),(1430,609)])
arrow([(1138,573),(1138,558),(1280,558),(1280,518)],parallel)
text(1148,549,"인출 뒤 AMR 복귀",16,parallel)
arrow([(1308,645),(1308,717)],data)
text(1320,675,"검체 결과 전송",16,data)

for x,color,label in [(50,main,"작업 순서"),(234,vision,"인식 결과"),(416,parallel,"검사와 병행"),(628,data,"PC2로 결과 전송")]:
    arrow([(x,861),(x+40,861)],color)
    text(x+48,861,label,17,color)
text(922,861,"완료 조건 · 빈 랙 배치 + 로봇팔 준비 + AMR 복귀",18,"#496274")
im.save(Path(__file__).with_name("functional_flowchart_lanes.png"))
