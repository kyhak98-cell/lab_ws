"""Render a compact ROS 2 node and interface diagram."""
from functools import lru_cache
from pathlib import Path
import subprocess
from PIL import Image, ImageDraw, ImageFont

path, index = subprocess.check_output(
    ["fc-match", "-f", "%{file} %{index}", "Noto Sans CJK KR"], text=True
).rsplit(" ", 1)
image = Image.new("RGB", (1600, 1310), "#f5f7fa")
draw = ImageDraw.Draw(image)
blue, green, purple = "#225683", "#176854", "#754d86"
ink, muted = "#142c3e", "#41596a"

@lru_cache(None)
def font(size):
    return ImageFont.truetype(path, size, index=int(index))

def text(x, y, value, size=21, color=ink, anchor="lm"):
    draw.text((x, y), value, font=font(size), fill=color, anchor=anchor)

def box(x, y, width, height, fill, outline=None):
    draw.rounded_rectangle((x, y, x+width, y+height), 13, fill=fill, outline=outline, width=2)

def node(x, y, width, title, name):
    box(x, y, width, 66, "#edf3fa", "#d3dfea")
    text(x+width/2, y+20, title, 20, anchor="mm")
    text(x+width/2, y+47, name, 16, muted, "mm")

def arrow(x, end, y, number, color=blue, both=False):
    draw.line((x,y,end,y), fill=color, width=3)
    sign = 1 if x < end else -1
    draw.polygon([(end,y),(end-10*sign,y-5),(end-10*sign,y+5)], fill=color)
    if both:
        draw.polygon([(x,y),(x+10*sign,y-5),(x+10*sign,y+5)], fill=color)
    text((x+end)/2, y-14, number, 16, color, "mm")

text(48,51,"ROS 2 노드 아키텍처",43)
text(49,93,"PC1 · Isaac Sim 및 Nav2     /     PC2 · 웹 대시보드     /     같은 LAN의 ROS 2 DDS",22,muted)

def v_arrow(x, start, end, color=blue):
    draw.line((x,start,x,end),fill=color,width=3)
    sign = 1 if start < end else -1
    draw.polygon([(x,end),(x-5,end-10*sign),(x+5,end-10*sign)],fill=color)

box(45,130,836,770,"white","#cbdbe8")
box(1095,130,460,770,"white","#c9dfd5")
text(67,162,"PC1  ·  Isaac Sim / ROS 2 Jazzy",26,blue)
text(1118,162,"PC2  ·  외부 웹 관제",26,green)
text(988,165,"ROS 2 DDS",16,muted,"mm")

node(72,210,291,"카메라 브리지","Isaac Sim")
node(491,210,360,"객체 인식","/conveyor_sort_vision")
arrow(367,487,247,"①")
node(72,358,340,"분류 제어","/integration_conveyor")
node(491,358,360,"랙 인계·검사 공정","/red_rack_handoff")
draw.line((570,276,570,327,242,327),fill=blue,width=3)
v_arrow(242,327,354)
v_arrow(570,327,278)
text(393,319,"② 인식 요청·결과",16,blue,"mm")
draw.line((517,276,517,297,187,297),fill=blue,width=3)
v_arrow(187,297,354)
text(350,287,"③ 벨트 정지",15,blue,"mm")
v_arrow(725,278,354)
v_arrow(725,298,277)
text(737,313,"② 요청·결과",16,blue)

node(72,478,340,"분류실 로봇팔","분류·적재 동작 (Isaac Sim)")
node(491,478,360,"검사실 1 로봇팔","검사·스캔·배치 동작 (Isaac Sim)")
v_arrow(242,426,474,purple)
v_arrow(671,426,474,purple)
text(254,449,"좌표 → 관절 목표",15,purple)
text(683,449,"좌표 → 8축 경로",15,purple)
v_arrow(816,475,426,purple)
text(808,465,"검사 결과",14,purple,"rm")

box(72,572,340,256,"#f5f0f8","#e3d8eb")
text(89,597,"② 인식 결과에 담기는 값",20,purple)
text(89,628,"랙 중심 XY · 회전각 · 슬롯 좌표/색",16,muted)
text(89,669,"분류실",18,purple)
text(89,695,"슬롯 색으로 집을 튜브 선택",16,muted)
text(89,718,"랙 좌표로 팔 자세·흡착 위치 계산",16,muted)
text(89,759,"검사실 1",18,purple)
text(89,785,"AMR 위 랙 인출 · 빈 랙 안착 목표 계산",16,muted)
text(89,810,"XY 레일 + 6축 팔 · RRT-Connect",16,muted)

node(491,612,360,"AMR 목표 수신","/sign_goal_listener")
draw.line((491,411,457,411,457,645),fill=blue,width=3)
arrow(457,488,645,"",blue)
arrow(457,489,411,"",blue)
text(447,583,"④",19,blue,"rm")
node(491,756,360,"Nav2 · 지도·경로·주행","/bt_navigator 등")
v_arrow(671,680,752,green)
text(684,712,"⑤",18,green)

node(1120,358,410,"검체·공정 수신","/smart_lab_data_receiver")
node(1120,612,410,"AMR 웹 명령 발행","/smart_lab_live_controls")
node(1120,756,410,"지도·경로·위치 수신","/smart_lab_map_monitor")
arrow(855,1116,397,"⑥",green)
arrow(1116,855,633,"⑧",blue)
arrow(855,1116,664,"⑨",purple,both=True)
arrow(855,1116,795,"⑦",green)
text(80,868,"보라  시뮬레이터 내부 팔 동작",17,purple)
text(485,868,"ROS 2 인터페이스 번호는 아래 표 참조",17,muted)

rows = [
    ("① 영상", "토픽 · /hospital/cctv/…/image_raw", "Image"),
    ("② 인식 요청·결과", "토픽 · /conveyor_sort/vision/request, /conveyor_sort/vision/result", "String"),
    ("③ 벨트 정지", "토픽 · /conveyor_sort/belt/stop", "String"),
    ("④ AMR 임무·상태", "토픽 · /hospital/amr/mission_request, /hospital/amr/mission_status", "String"),
    ("⑤ 목표 이동", "액션 · /navigate_to_pose", "NavigateToPose"),
    ("⑥ 검체·공정 정보", "토픽 · /smart_lab/specimen/scanned, /smart_lab/events", "String"),
    ("⑦ 지도·경로·위치", "토픽 · /map, /plan, /tf, /tf_static", "OccupancyGrid · Path · TFMessage"),
    ("⑧ 웹 명령", "토픽 · /call_room, /amr/emergency_stop, /lab_id", "Bool · Int32"),
    ("⑨ 상태·처리 결과", "서비스 · /amr/web_status, /web/amr/*_result", "Trigger · SetBool"),
]
for j,(title, endpoint, type_name) in enumerate(rows):
    y = 930 + j*37
    draw.rectangle((45,y,1555,y+34),fill="white" if j%2==0 else "#edf2f7")
    text(62,y+17,title,18)
    text(290,y+17,endpoint,17)
    text(1240,y+17,type_name,16,muted)

image.save(Path(__file__).with_name("node_architecture.png"))
