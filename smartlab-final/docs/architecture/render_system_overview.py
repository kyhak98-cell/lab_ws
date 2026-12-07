"""Render the overview as editable SVG text and a matching PNG."""
import ctypes as c
from pathlib import Path
from xml.etree.ElementTree import Element, SubElement, ElementTree

out = Path(__file__).resolve().parent
svg = Element("svg", xmlns="http://www.w3.org/2000/svg", width="1600", height="1080",
              viewBox="0 0 1600 1080", role="img", attrib={"aria-labelledby": "title"})
ink, muted = "#203447", "#506272"
blue, green, purple = "#245984", "#176452", "#6e4985"
fills = {blue: "#edf3fa", green: "#eaf5ee", purple: "#f4eef8"}

def rect(x, y, w, h, fill, stroke="none", radius=15):
    SubElement(svg, "rect", dict(x=str(x), y=str(y), width=str(w), height=str(h),
                                rx=str(radius), fill=fill, stroke=stroke))

def text(x, y, value, size=21, color=ink, bold=False, **attrs):
    SubElement(svg, "text", dict(x=str(x), y=str(y), fill=color, **{
        "font-family": "Noto Sans KR, Noto Sans CJK KR, sans-serif",
        "font-size": str(size), "font-weight": "700" if bold else "400", **attrs,
    })).text = value

def arrow(points, color=blue):
    SubElement(svg, "polyline", {"points": " ".join(f"{x},{y}" for x,y in points),
        "fill": "none", "stroke": color, "stroke-width": "3", "stroke-linejoin": "round",
        "marker-end": f"url(#arrow-{color[1:]})"})

defs = SubElement(svg, "defs")
for color in (blue, green, purple):
    marker = SubElement(defs, "marker", id=f"arrow-{color[1:]}", viewBox="0 0 10 10",
                        refX="9", refY="5", markerWidth="3.4", markerHeight="3.4", orient="auto")
    SubElement(marker, "path", d="M0 0 L10 5 L0 10 Z", fill=color)

def card(x, y, w, h, title, lines, color, tag=None):
    rect(x, y, w, h, fills[color])
    text(x+15, y+28, title, 21, color, True)
    if tag:
        text(x+w-12, y+20, tag, 13, color, **{"text-anchor": "end"})
    for index, content in enumerate(lines):
        text(x+15, y+53+index*25, content, 17, muted)

rect(0,0,1600,1080,"#f6f8fb",radius=0)
text(45,72,"검체 이송·검사 시스템 아키텍처",46,bold=True,id="title")
for x,title,tag in [(44,"PC1 · 병원 시뮬레이션","Isaac Sim"),(986,"PC2 · 외부 웹 관제",None)]:
    rect(x,124,570,835,"white","#ccd9e4",20)
    text(x+24,174,title,31,blue,True)
    if tag:
        text(x+546,170,tag,15,blue,**{"text-anchor":"end"})
rect(637,124,326,835,"#edf3f5","#d3e0e5",20)
text(800,164,"PC 간 통신 · ROS 2 DDS",23,blue,True,**{"text-anchor":"middle"})
text(800,195,"같은 LAN · 배포 구성에 중계 없음",17,muted,**{"text-anchor":"middle"})

card(70,218,192,103,"객체 인식",["튜브 색·랙 위치 확인"],green,"YOLO")
card(320,218,265,103,"공정 제어",["작업 요청·결과 취합"],blue)
rect(86,412,499,166,"#faf7fc","#ddcfe6")
text(102,440,"로봇팔",21,purple,True)
card(103,463,221,95,"분류실",["튜브 분류·랙 적재"],purple)
card(343,463,222,95,"검사실 1",["검사·스캔·빈 랙 배치"],purple)
card(104,685,481,160,"운반 로봇 (AMR)",["검사실 1 이송·Room 복귀","검사실 2도 이동 목표로 지정 가능"],blue,"Nav2")
text(119,822,"목표 이동 액션 (NavigateToPose)",15,blue)

arrow([(262,275),(320,275)],green)
text(291,258,"인식 결과",13,green,**{"text-anchor":"middle"})
arrow([(366,321),(366,366),(213,366),(213,462)])
text(222,389,"분류·적재 요청 / 인식 결과",15,blue)
arrow([(414,321),(414,462)])
text(422,401,"검사 요청",15,blue)
arrow([(551,463),(551,322)],purple)
text(558,397,"ID·결과",14,purple)
# Dedicated route along the left inside edge of PC1 for the AMR goal.
arrow([(366,345),(66,345),(66,750),(103,750)])
text(77,652,"이송·복귀 요청",16,blue)

card(1013,232,478,84,"검체·공정 정보 수신기",["검체 결과와 작업 상태 수신"],green)
card(1013,357,478,84,"검사 기록 DB",["검체별 결과 저장"],green,"SQLite")
card(1013,530,478,103,"웹 대시보드",["검사 결과와 AMR 위치·경로 표시"],green,"Flask")
card(1013,681,220,84,"주행 정보 수신기",["지도·위치·경로 수신"],green)
card(1254,681,237,84,"사용자 브라우저",["결과 조회·운반 로봇 조작"],green,"HTTP")
card(1013,814,478,85,"AMR 명령 송신",["웹 버튼 입력을 ROS 2 명령으로 발행"],blue,"rclpy")
arrow([(1210,316),(1210,357)],green)
text(1220,345,"저장",15,green)
arrow([(1491,398),(1523,398),(1523,567),(1492,567)],green)
text(1479,484,"기록 조회",15,green,**{"text-anchor":"end"})
arrow([(1123,681),(1123,634)],green)
arrow([(1371,633),(1371,680)],green)
arrow([(1412,681),(1412,634)],green)
arrow([(1491,611),(1529,611),(1529,856),(1492,856)],blue)

# Three cross-PC links use independent horizontal routes.
arrow([(585,274),(1013,274)],green)
text(800,257,"검체·공정 정보",21,green,True,**{"text-anchor":"middle"})
text(800,303,"토픽 · ID, 이름, 검사 결과, 작업 상태",15,muted,**{"text-anchor":"middle"})
arrow([(585,713),(1013,713)],blue)
text(800,695,"AMR 위치·경로",21,blue,True,**{"text-anchor":"middle"})
text(800,742,"토픽 · 지도, 경로, 좌표 변환",15,muted,**{"text-anchor":"middle"})
arrow([(1013,855),(623,855),(623,803),(586,803)],blue)
text(800,837,"호출·정지·재개",21,blue,True,**{"text-anchor":"middle"})
text(800,883,"명령 토픽 · 상태 조회와 처리 결과는 서비스",15,muted,**{"text-anchor":"middle"})

for x,color,label in [(494,blue,"제어·주행"),(705,green,"인식·데이터"),(934,purple,"로봇팔·검사")]:
    rect(x,1004,16,16,color,radius=4)
    text(x+25,1019,label,19,muted)

svg_path = out / "system_overview.svg"
ElementTree(svg).write(svg_path, encoding="utf-8", xml_declaration=True)

def binding(lib, name, result, *args):
    func = getattr(lib, name)
    func.restype, func.argtypes = result, args
    return func

rsvg = c.CDLL("librsvg-2.so.2")
cairo = c.CDLL("libcairo.so.2")
ptr, integer, chars = c.c_void_p, c.c_int, c.c_char_p
handle = binding(rsvg, "rsvg_handle_new_from_file", ptr, chars, ptr)(bytes(svg_path), None)
surface = binding(cairo, "cairo_image_surface_create", ptr, integer, integer, integer)(0,1600,1080)
context = binding(cairo, "cairo_create", ptr, ptr)(surface)
if not handle or not binding(rsvg, "rsvg_handle_render_cairo", integer, ptr, ptr)(handle,context):
    raise RuntimeError("SVG render failed")
if binding(cairo, "cairo_surface_write_to_png", integer, ptr, chars)(
    surface, bytes(out / "system_overview.png")
):
    raise RuntimeError("PNG save failed")
