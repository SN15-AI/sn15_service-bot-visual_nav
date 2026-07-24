from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from xml.sax.saxutils import escape
from zipfile import ZIP_DEFLATED, ZipFile


EMU_PER_INCH = 914400
SLIDE_W = 12192000
SLIDE_H = 6858000


def emu(inches: float) -> int:
    return int(inches * EMU_PER_INCH)


def xml_escape(value: str) -> str:
    return escape(value, {'"': "&quot;"})


@dataclass
class Shape:
    xml: str


class Slide:
    def __init__(self, title: str | None = None, subtitle: str | None = None) -> None:
        self.shapes: list[Shape] = []
        self.images: list[tuple[str, Path, str]] = []
        self._shape_id = 2
        self._rel_id = 2
        self.background = "0E141B"
        if title:
            self.textbox(title, 0.55, 0.35, 12.2, 0.55, size=28, bold=True, color="FFFFFF")
        if subtitle:
            self.textbox(subtitle, 0.58, 0.95, 12.0, 0.35, size=12, color="B9C7D6")

    def _next_id(self) -> int:
        value = self._shape_id
        self._shape_id += 1
        return value

    def _next_rel_id(self) -> str:
        value = f"rId{self._rel_id}"
        self._rel_id += 1
        return value

    def textbox(
        self,
        text: str,
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        size: int = 14,
        bold: bool = False,
        color: str = "EAF2F8",
        fill: str | None = None,
        line: str | None = None,
        radius: bool = False,
        margin_l: int = 91440,
        margin_r: int = 91440,
        align: str = "l",
    ) -> None:
        shape_id = self._next_id()
        fill_xml = f'<a:solidFill><a:srgbClr val="{fill}"/></a:solidFill>' if fill else "<a:noFill/>"
        line_xml = f'<a:ln><a:solidFill><a:srgbClr val="{line}"/></a:solidFill></a:ln>' if line else "<a:ln><a:noFill/></a:ln>"
        geom = "roundRect" if radius else "rect"
        paragraphs = "".join(
            _paragraph(part, size=size, bold=bold, color=color, align=align)
            for part in text.split("\n")
        )
        self.shapes.append(
            Shape(
                f"""
                <p:sp>
                  <p:nvSpPr><p:cNvPr id="{shape_id}" name="TextBox {shape_id}"/><p:cNvSpPr txBox="1"/><p:nvPr/></p:nvSpPr>
                  <p:spPr>
                    <a:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm>
                    <a:prstGeom prst="{geom}"><a:avLst/></a:prstGeom>
                    {fill_xml}
                    {line_xml}
                  </p:spPr>
                  <p:txBody>
                    <a:bodyPr wrap="square" lIns="{margin_l}" rIns="{margin_r}" tIns="45720" bIns="45720"/>
                    <a:lstStyle/>
                    {paragraphs}
                  </p:txBody>
                </p:sp>
                """
            )
        )

    def bullet_box(
        self,
        items: list[str],
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        title: str | None = None,
        fill: str = "151D26",
        line: str = "324256",
    ) -> None:
        if title:
            self.textbox(title, x, y, w, 0.35, size=13, bold=True, color="FFFFFF")
            y += 0.45
            h -= 0.45
        text = "\n".join(f"• {item}" for item in items)
        self.textbox(text, x, y, w, h, size=13, color="DDE8F1", fill=fill, line=line, radius=True)

    def pill(self, text: str, x: float, y: float, w: float, color: str = "22C55E") -> None:
        self.textbox(text, x, y, w, 0.35, size=10, bold=True, color="06110B", fill=color, line=color, radius=True, align="ctr")

    def route(self, labels: list[str], x: float, y: float, box_w: float, box_h: float, gap: float) -> None:
        for index, label in enumerate(labels):
            bx = x + index * (box_w + gap)
            self.textbox(label, bx, y, box_w, box_h, size=15, bold=True, color="FFFFFF", fill="12351F", line="22C55E", radius=True, align="ctr")
            if index < len(labels) - 1:
                self.textbox("→", bx + box_w + 0.06, y + 0.09, gap - 0.12, box_h - 0.16, size=24, bold=True, color="7DD3FC", align="ctr")

    def picture(self, path: Path, x: float, y: float, w: float, h: float) -> None:
        shape_id = self._next_id()
        rel_id = self._next_rel_id()
        ext = path.suffix.lower().lstrip(".") or "png"
        media_name = f"image_{shape_id}.{ext}"
        self.images.append((rel_id, path, media_name))
        self.shapes.append(
            Shape(
                f"""
                <p:pic>
                  <p:nvPicPr>
                    <p:cNvPr id="{shape_id}" name="{xml_escape(path.name)}"/>
                    <p:cNvPicPr/>
                    <p:nvPr/>
                  </p:nvPicPr>
                  <p:blipFill>
                    <a:blip r:embed="{rel_id}"/>
                    <a:stretch><a:fillRect/></a:stretch>
                  </p:blipFill>
                  <p:spPr>
                    <a:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm>
                    <a:prstGeom prst="rect"><a:avLst/></a:prstGeom>
                  </p:spPr>
                </p:pic>
                """
            )
        )

    def mode_card(self, mode: str, route: str, purpose: str, x: float, y: float, w: float, h: float) -> None:
        self.textbox(mode, x, y, w, 0.32, size=14, bold=True, color="FFFFFF")
        self.textbox(route, x, y + 0.36, w, 0.34, size=11, bold=True, color="7DD3FC")
        self.textbox(purpose, x, y + 0.78, w, h - 0.78, size=11, color="DDE8F1", fill="121A23", line="334155", radius=True)

    def table(self, headers: list[str], rows: list[list[str]], x: float, y: float, widths: list[float], row_h: float) -> None:
        for col, header in enumerate(headers):
            self.textbox(header, x + sum(widths[:col]), y, widths[col], row_h, size=11, bold=True, color="FFFFFF", fill="1F3A2B", line="22C55E")
        for row_index, row in enumerate(rows):
            for col, cell in enumerate(row):
                self.textbox(cell, x + sum(widths[:col]), y + (row_index + 1) * row_h, widths[col], row_h, size=10, color="E5EEF8", fill="101820", line="334155")

    def xml(self) -> str:
        shapes = "\n".join(shape.xml for shape in self.shapes)
        return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<p:sld xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"
       xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"
       xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main">
  <p:cSld>
    <p:bg><p:bgPr><a:solidFill><a:srgbClr val="{self.background}"/></a:solidFill><a:effectLst/></p:bgPr></p:bg>
    <p:spTree>
      <p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr>
      <p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/><a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr>
      {shapes}
    </p:spTree>
  </p:cSld>
  <p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr>
</p:sld>"""


def _paragraph(text: str, *, size: int, bold: bool, color: str, align: str) -> str:
    bold_attr = ' b="1"' if bold else ""
    return f"""
    <a:p>
      <a:pPr algn="{align}"/>
      <a:r>
        <a:rPr lang="en-US" sz="{size * 100}"{bold_attr}>
          <a:solidFill><a:srgbClr val="{color}"/></a:solidFill>
        </a:rPr>
        <a:t>{xml_escape(text)}</a:t>
      </a:r>
    </a:p>
    """


def build_slides() -> list[Slide]:
    slides: list[Slide] = []
    design_image = Path("docs/assets/service_food_delivery_robot.png")

    s = Slide()
    s.textbox("About SN15 Service Bot", 0.7, 0.55, 11.7, 0.75, size=32, bold=True, color="FFFFFF")
    s.textbox("A restaurant service / food-delivery robot built to move between tables, counter, and kitchen with simple waiter controls and admin diagnostics.", 0.75, 1.35, 11.2, 0.62, size=15, color="B9C7D6")
    s.route(["TABLE", "COUNTER", "KITCHEN"], 0.75, 2.55, 2.15, 0.75, 0.72)
    s.bullet_box(
        [
            "Helps restaurant staff reduce repeated walking.",
            "Supports table delivery, counter routing, kitchen return, and patrol workflows.",
            "Separates waiter operation from admin troubleshooting.",
            "Uses ROS navigation, mapping, obstacle sensing, and safety limits.",
        ],
        0.8,
        3.85,
        11.2,
        1.75,
        title="Purpose",
        fill="10231B",
        line="22C55E",
    )
    s.pill("SERVICE / FOOD DELIVERY ROBOT", 0.75, 6.0, 2.75)
    slides.append(s)

    s = Slide("Exclusive Design", "Service / Food Delivery Robot concept for restaurant operation.")
    if design_image.exists():
        s.picture(design_image, 0.55, 1.25, 6.05, 4.95)
        s.textbox("Editable notes", 7.0, 1.45, 4.9, 0.35, size=13, bold=True, color="FFFFFF")
    else:
        s.textbox(
            "Place the service / food delivery robot design image here",
            0.75,
            1.3,
            5.75,
            4.6,
            size=19,
            bold=True,
            color="FFFFFF",
            fill="111827",
            line="38BDF8",
            radius=True,
            align="ctr",
        )
        s.textbox("Image file expected at:\ndocs/assets/service_food_delivery_robot.png", 1.35, 4.65, 4.55, 0.7, size=11, color="B9C7D6", align="ctr")
        s.textbox("Editable notes", 7.0, 1.45, 4.9, 0.35, size=13, bold=True, color="FFFFFF")
    s.bullet_box(
        [
            "Compact restaurant-service body with tray space for food delivery.",
            "Front, side, back, top, and base design references.",
            "Sensor layout covers front, side, and rear obstacle awareness.",
            "The design supports kitchen, counter, table, and patrol service routes.",
        ],
        7.0,
        1.9,
        4.95,
        3.45,
        title=None,
        fill="121A23",
        line="334155",
    )
    s.textbox("This slide is intentionally image-led so the design is the first clear product signal after the intro.", 7.0, 5.55, 4.95, 0.58, size=11, color="FDE68A", fill="2A2113", line="F59E0B", radius=True)
    slides.append(s)

    s = Slide("What The Bot Does", "A service assistant that reduces waiter walking and keeps routing consistent.")
    s.bullet_box([
        "Moves between selected restaurant tables, counter, and kitchen/home.",
        "Supports waiter dispatch from a simple user panel.",
        "Lets admin launch/kill stack, inspect logs, assign points, and troubleshoot.",
        "Uses ROS/Nav2, map localization, obstacle sensing, and safety gates.",
    ], 0.65, 1.55, 5.8, 4.4, title="Core Function")
    s.bullet_box([
        "Table selection: t1 to t6",
        "Service modes: 4",
        "Main route tokens: table, counter, kitchen",
        "Operator roles: waiter and admin",
    ], 7.0, 1.55, 5.4, 4.4, title="Operational Facts", fill="10231B", line="22C55E")
    slides.append(s)

    s = Slide("System Integration", "How the service command moves from UI to robot motion.")
    s.route(["WEB UI", "PATROL MISSION", "NAV2", "SAFETY GATE", "DRIVE BRIDGE"], 0.55, 2.1, 1.95, 0.68, 0.38)
    s.bullet_box([
        "UI publishes table/mode/dispatch commands.",
        "Patrol mission converts selected mode into waypoint goals.",
        "Nav2 plans and follows the route on the map.",
        "Safety gate and collision monitor stop unsafe commands.",
        "Drive bridge sends bounded wheel commands to the motor layer.",
    ], 1.0, 3.45, 11.0, 2.2, title="Runtime Flow")
    slides.append(s)

    s = Slide("Available Service Modes", "All modes use table selection, but the route sequence changes.")
    s.table(
        ["Mode", "Route", "Best Use"],
        [
            ["Mode 1", "TABLE → COUNTER → KITCHEN", "Serve table, visit counter, return home."],
            ["Mode 2", "TABLE → TABLE → COUNTER → KITCHEN", "Handle two table visits before counter/home."],
            ["Mode 3", "TABLE → KITCHEN", "Direct return from selected table to kitchen."],
            ["Mode 4", "TABLE → TABLE → KITCHEN", "Two table visits, then kitchen/home."],
        ],
        0.65,
        1.55,
        [1.35, 4.4, 6.2],
        0.7,
    )
    s.textbox("Note: UI labels now use table-based wording, not fixed t1 wording. The waiter selects the required table each run.", 0.75, 5.35, 11.5, 0.55, size=12, color="B9C7D6", fill="111827", line="334155", radius=True)
    slides.append(s)

    s = Slide("Waiter/User Panel", "Simple operations only; no troubleshooting details exposed.")
    s.bullet_box([
        "Service page: select mode and table, then start service.",
        "Patrolling page: start/cancel patrol where allowed.",
        "Map page: visible for location awareness.",
        "Robot Stack controls: Start, Kill, Refresh only.",
        "No launch logs, error diagnostics, or point editing in waiter view.",
    ], 0.8, 1.55, 5.8, 4.6, title="Waiter Access")
    s.mode_card("Waiter Role", "S + P", "Service and Patrolling workflows only. Keeps the interface clean during restaurant service.", 7.25, 2.0, 4.5, 2.2)
    slides.append(s)

    s = Slide("Admin Panel", "Full control and troubleshooting for the technical operator.")
    s.bullet_box([
        "Service page plus Assign Patrol Points and Patrolling.",
        "Launch Info + Errors visible on map/admin space.",
        "Can inspect logs, stack state, ROS topic readiness, and graph status.",
        "Can rectify issues without exposing them to waiter users.",
    ], 0.8, 1.55, 5.9, 4.4, title="Admin Access", fill="1B1B24", line="6366F1")
    s.mode_card("Admin Role", "S + A + P", "Service, Assign Patrol Points, and Patrolling with launch diagnostics and recovery controls.", 7.35, 1.85, 4.4, 2.35)
    s.textbox("Admin should be the only role that sees launch logs, ROS errors, map diagnostics, and point editing.", 7.35, 4.65, 4.4, 0.95, size=12, color="FDE68A", fill="2A2113", line="F59E0B", radius=True)
    slides.append(s)

    s = Slide("Why It Helps Restaurants", "The bot supports staff during repetitive service movement.")
    s.bullet_box([
        "Reduces repeated walking between kitchen, counter, and tables.",
        "Keeps service routes consistent during busy hours.",
        "Lets waiters focus on guests instead of transport tasks.",
        "Can support patrol/check rounds in quiet periods.",
        "Admin diagnostics reduce downtime when a stack/sensor issue occurs.",
    ], 0.8, 1.45, 5.8, 4.8, title="Restaurant Value", fill="10231B", line="22C55E")
    s.bullet_box([
        "Dine-in restaurants",
        "Cafes and food courts",
        "Kitchen-to-counter transfer",
        "Table service assist",
        "Repeat route operations",
    ], 7.15, 1.45, 5.0, 4.8, title="Good Fit")
    slides.append(s)

    s = Slide("Navigation And Safety", "The robot plans routes but safety layers can stop or slow motion.")
    s.bullet_box([
        "Nav2 creates the planned route on the restaurant map.",
        "RPLidar detects nearby 2D obstacles around the robot.",
        "OAK depth provides front obstacle/depth information when enabled.",
        "Collision monitor and safety gate prevent risky forward movement.",
        "Recovery behavior waits, backs up slowly, and lets Nav2 replan.",
    ], 0.75, 1.45, 5.95, 4.9, title="Navigation Stack")
    s.route(["SENSORS", "COSTMAP", "PLANNER", "CONTROLLER", "SAFETY"], 7.05, 2.2, 1.02, 0.58, 0.26)
    s.textbox("Safety tuning should be validated with the real robot, especially obstacle distance, inflation radius, and wheel feedback.", 7.0, 4.1, 5.15, 1.0, size=12, color="FECACA", fill="2A1519", line="EF4444", radius=True)
    slides.append(s)

    s = Slide("Mapping And Sensor Fusion", "The mapping stack fuses RPLidar scan geometry with OAK depth projection.")
    s.route(["RPLIDAR /scan", "SCAN MERGER", "FUSED SCAN", "SLAM TOOLBOX", "MAP"], 0.55, 1.8, 1.95, 0.62, 0.34)
    s.route(["OAK DEPTH", "DEPTH SCAN", "FUSED SCAN"], 0.55, 3.05, 1.95, 0.62, 0.34)
    s.bullet_box([
        "Fusion happens after OAK depth is converted into LaserScan format.",
        "Both scans are projected into base_link.",
        "Each output angle bin keeps the nearest detected obstacle.",
        "slam_toolbox builds a 5 cm occupancy grid from /sn15/fused_mapping_scan.",
    ], 0.85, 4.25, 11.2, 1.55, title="Fusion Notes", fill="111827", line="334155")
    slides.append(s)

    return slides


def write_pptx(path: Path, slides: list[Slide]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(path, "w", ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types(len(slides)))
        zf.writestr("_rels/.rels", root_rels())
        zf.writestr("docProps/core.xml", core_props())
        zf.writestr("docProps/app.xml", app_props(len(slides)))
        zf.writestr("ppt/presentation.xml", presentation_xml(len(slides)))
        zf.writestr("ppt/_rels/presentation.xml.rels", presentation_rels(len(slides)))
        zf.writestr("ppt/theme/theme1.xml", theme_xml())
        zf.writestr("ppt/slideMasters/slideMaster1.xml", slide_master_xml())
        zf.writestr("ppt/slideMasters/_rels/slideMaster1.xml.rels", slide_master_rels())
        zf.writestr("ppt/slideLayouts/slideLayout1.xml", slide_layout_xml())
        zf.writestr("ppt/slideLayouts/_rels/slideLayout1.xml.rels", slide_layout_rels())
        for index, slide in enumerate(slides, start=1):
            zf.writestr(f"ppt/slides/slide{index}.xml", slide.xml())
            zf.writestr(f"ppt/slides/_rels/slide{index}.xml.rels", slide_rels(slide))
            for _, image_path, media_name in slide.images:
                zf.writestr(f"ppt/media/{media_name}", image_path.read_bytes())


def content_types(count: int) -> str:
    slide_overrides = "\n".join(
        f'<Override PartName="/ppt/slides/slide{i}.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.slide+xml"/>'
        for i in range(1, count + 1)
    )
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Default Extension="png" ContentType="image/png"/>
  <Default Extension="jpg" ContentType="image/jpeg"/>
  <Default Extension="jpeg" ContentType="image/jpeg"/>
  <Override PartName="/docProps/core.xml" ContentType="application/vnd.openxmlformats-package.core-properties+xml"/>
  <Override PartName="/docProps/app.xml" ContentType="application/vnd.openxmlformats-officedocument.extended-properties+xml"/>
  <Override PartName="/ppt/presentation.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.presentation.main+xml"/>
  <Override PartName="/ppt/slideMasters/slideMaster1.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.slideMaster+xml"/>
  <Override PartName="/ppt/slideLayouts/slideLayout1.xml" ContentType="application/vnd.openxmlformats-officedocument.presentationml.slideLayout+xml"/>
  <Override PartName="/ppt/theme/theme1.xml" ContentType="application/vnd.openxmlformats-officedocument.theme+xml"/>
  {slide_overrides}
</Types>"""


def root_rels() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="ppt/presentation.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties" Target="docProps/core.xml"/>
  <Relationship Id="rId3" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/extended-properties" Target="docProps/app.xml"/>
</Relationships>"""


def core_props() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties"
  xmlns:dc="http://purl.org/dc/elements/1.1/"
  xmlns:dcterms="http://purl.org/dc/terms/"
  xmlns:dcmitype="http://purl.org/dc/dcmitype/"
  xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
  <dc:title>SN15 Service Bot Overview</dc:title>
  <dc:creator>SN15 AI &amp; Robotics</dc:creator>
  <cp:lastModifiedBy>Codex</cp:lastModifiedBy>
  <dcterms:created xsi:type="dcterms:W3CDTF">2026-07-21T00:00:00Z</dcterms:created>
  <dcterms:modified xsi:type="dcterms:W3CDTF">2026-07-21T00:00:00Z</dcterms:modified>
</cp:coreProperties>"""


def app_props(count: int) -> str:
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties"
  xmlns:vt="http://schemas.openxmlformats.org/officeDocument/2006/docPropsVTypes">
  <Application>SN15 PPTX Generator</Application>
  <PresentationFormat>On-screen Show (16:9)</PresentationFormat>
  <Slides>{count}</Slides>
</Properties>"""


def presentation_xml(count: int) -> str:
    sld_ids = "\n".join(f'<p:sldId id="{255 + i}" r:id="rId{i}"/>' for i in range(2, count + 2))
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<p:presentation xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"
  xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"
  xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main">
  <p:sldMasterIdLst><p:sldMasterId id="2147483648" r:id="rId1"/></p:sldMasterIdLst>
  <p:sldIdLst>{sld_ids}</p:sldIdLst>
  <p:sldSz cx="{SLIDE_W}" cy="{SLIDE_H}" type="wide"/>
  <p:notesSz cx="6858000" cy="9144000"/>
</p:presentation>"""


def presentation_rels(count: int) -> str:
    rels = ['<Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideMaster" Target="slideMasters/slideMaster1.xml"/>']
    for i in range(1, count + 1):
        rels.append(f'<Relationship Id="rId{i + 1}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slide" Target="slides/slide{i}.xml"/>')
    return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  {' '.join(rels)}
</Relationships>"""


def slide_rels(slide: Slide) -> str:
    image_rels = "\n".join(
        f'  <Relationship Id="{rel_id}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="../media/{media_name}"/>'
        for rel_id, _, media_name in slide.images
    )
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideLayout" Target="../slideLayouts/slideLayout1.xml"/>
""" + image_rels + """
</Relationships>"""


def slide_master_rels() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideLayout" Target="../slideLayouts/slideLayout1.xml"/>
  <Relationship Id="rId2" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/theme" Target="../theme/theme1.xml"/>
</Relationships>"""


def slide_layout_rels() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideMaster" Target="../slideMasters/slideMaster1.xml"/>
</Relationships>"""


def slide_master_xml() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<p:sldMaster xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"
  xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"
  xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main">
  <p:cSld><p:spTree><p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/><a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr></p:spTree></p:cSld>
  <p:clrMap bg1="lt1" tx1="dk1" bg2="lt2" tx2="dk2" accent1="accent1" accent2="accent2" accent3="accent3" accent4="accent4" accent5="accent5" accent6="accent6" hlink="hlink" folHlink="folHlink"/>
  <p:sldLayoutIdLst><p:sldLayoutId id="2147483649" r:id="rId1"/></p:sldLayoutIdLst>
  <p:txStyles><p:titleStyle/><p:bodyStyle/><p:otherStyle/></p:txStyles>
</p:sldMaster>"""


def slide_layout_xml() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<p:sldLayout xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"
  xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"
  xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main" type="blank" preserve="1">
  <p:cSld name="Blank"><p:spTree><p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/><a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr></p:spTree></p:cSld>
  <p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr>
</p:sldLayout>"""


def theme_xml() -> str:
    return """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<a:theme xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" name="SN15 Dark">
  <a:themeElements>
    <a:clrScheme name="SN15">
      <a:dk1><a:srgbClr val="0E141B"/></a:dk1><a:lt1><a:srgbClr val="FFFFFF"/></a:lt1>
      <a:dk2><a:srgbClr val="111827"/></a:dk2><a:lt2><a:srgbClr val="E5EEF8"/></a:lt2>
      <a:accent1><a:srgbClr val="22C55E"/></a:accent1><a:accent2><a:srgbClr val="38BDF8"/></a:accent2>
      <a:accent3><a:srgbClr val="F59E0B"/></a:accent3><a:accent4><a:srgbClr val="EF4444"/></a:accent4>
      <a:accent5><a:srgbClr val="6366F1"/></a:accent5><a:accent6><a:srgbClr val="14B8A6"/></a:accent6>
      <a:hlink><a:srgbClr val="38BDF8"/></a:hlink><a:folHlink><a:srgbClr val="818CF8"/></a:folHlink>
    </a:clrScheme>
    <a:fontScheme name="SN15"><a:majorFont><a:latin typeface="Aptos Display"/></a:majorFont><a:minorFont><a:latin typeface="Aptos"/></a:minorFont></a:fontScheme>
    <a:fmtScheme name="SN15"><a:fillStyleLst/><a:lnStyleLst/><a:effectStyleLst/><a:bgFillStyleLst/></a:fmtScheme>
  </a:themeElements>
</a:theme>"""


def main() -> None:
    output = Path("docs/SN15_Service_Bot_Editable_Overview.pptx")
    write_pptx(output, build_slides())
    print(output)


if __name__ == "__main__":
    main()
