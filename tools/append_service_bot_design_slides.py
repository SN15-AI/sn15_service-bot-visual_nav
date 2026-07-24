from __future__ import annotations

from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.sax.saxutils import escape
from zipfile import ZIP_DEFLATED, ZipFile
import re
import shutil
import xml.etree.ElementTree as ET


EMU_PER_INCH = 914400
SLIDE_W = 12192000
SLIDE_H = 6858000
PML = "http://schemas.openxmlformats.org/presentationml/2006/main"
REL = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
PKG_REL = "http://schemas.openxmlformats.org/package/2006/relationships"
CT = "http://schemas.openxmlformats.org/package/2006/content-types"


ET.register_namespace("p", PML)
ET.register_namespace("r", REL)
ET.register_namespace("a", "http://schemas.openxmlformats.org/drawingml/2006/main")
ET.register_namespace("", CT)


def emu(inches: float) -> int:
    return int(inches * EMU_PER_INCH)


def xml_escape(value: str) -> str:
    return escape(value, {'"': "&quot;"})


class SlideBuilder:
    def __init__(self, title: str, subtitle: str | None = None) -> None:
        self.shapes: list[str] = []
        self.images: list[tuple[str, Path, str]] = []
        self.shape_id = 2
        self.rel_id = 2
        self.textbox(title, 0.55, 0.35, 12.1, 0.55, size=29, bold=True, color="FFFFFF")
        if subtitle:
            self.textbox(subtitle, 0.58, 0.92, 12.0, 0.35, size=12, color="B9C7D6")

    def _shape_id(self) -> int:
        value = self.shape_id
        self.shape_id += 1
        return value

    def _rel_id(self) -> str:
        value = f"rId{self.rel_id}"
        self.rel_id += 1
        return value

    def textbox(
        self,
        text: str,
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        size: int = 13,
        bold: bool = False,
        color: str = "EAF2F8",
        fill: str | None = None,
        line: str | None = None,
        radius: bool = False,
        align: str = "l",
    ) -> None:
        shape_id = self._shape_id()
        fill_xml = f'<a:solidFill><a:srgbClr val="{fill}"/></a:solidFill>' if fill else "<a:noFill/>"
        line_xml = f'<a:ln><a:solidFill><a:srgbClr val="{line}"/></a:solidFill></a:ln>' if line else "<a:ln><a:noFill/></a:ln>"
        geom = "roundRect" if radius else "rect"
        paragraphs = "".join(
            f"""
            <a:p>
              <a:pPr algn="{align}"/>
              <a:r>
                <a:rPr lang="en-US" sz="{size * 100}"{' b="1"' if bold else ''}>
                  <a:solidFill><a:srgbClr val="{color}"/></a:solidFill>
                </a:rPr>
                <a:t>{xml_escape(part)}</a:t>
              </a:r>
            </a:p>
            """
            for part in text.split("\n")
        )
        self.shapes.append(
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
                <a:bodyPr wrap="square" lIns="91440" rIns="91440" tIns="45720" bIns="45720"/>
                <a:lstStyle/>
                {paragraphs}
              </p:txBody>
            </p:sp>
            """
        )

    def image(self, image_path: Path, x: float, y: float, w: float, h: float, media_name: str) -> None:
        shape_id = self._shape_id()
        rel_id = self._rel_id()
        self.images.append((rel_id, image_path, media_name))
        self.shapes.append(
            f"""
            <p:pic>
              <p:nvPicPr><p:cNvPr id="{shape_id}" name="{xml_escape(image_path.name)}"/><p:cNvPicPr/><p:nvPr/></p:nvPicPr>
              <p:blipFill><a:blip r:embed="{rel_id}"/><a:stretch><a:fillRect/></a:stretch></p:blipFill>
              <p:spPr>
                <a:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm>
                <a:prstGeom prst="rect"><a:avLst/></a:prstGeom>
              </p:spPr>
            </p:pic>
            """
        )

    def route(self, labels: list[str], x: float, y: float, box_w: float, gap: float) -> None:
        for index, label in enumerate(labels):
            bx = x + index * (box_w + gap)
            self.textbox(label, bx, y, box_w, 0.54, size=12, bold=True, color="FFFFFF", fill="12351F", line="22C55E", radius=True, align="ctr")
            if index < len(labels) - 1:
                self.textbox("→", bx + box_w + 0.04, y + 0.07, gap - 0.08, 0.36, size=20, bold=True, color="7DD3FC", align="ctr")

    def xml(self) -> str:
        return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<p:sld xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main"
       xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships"
       xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main">
  <p:cSld>
    <p:bg><p:bgPr><a:solidFill><a:srgbClr val="0E141B"/></a:solidFill><a:effectLst/></p:bgPr></p:bg>
    <p:spTree>
      <p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr>
      <p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/><a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr>
      {''.join(self.shapes)}
    </p:spTree>
  </p:cSld>
  <p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr>
</p:sld>"""

    def rels_xml(self) -> str:
        image_rels = "\n".join(
            f'  <Relationship Id="{rel_id}" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" Target="../media/{media_name}"/>'
            for rel_id, _, media_name in self.images
        )
        return f"""<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideLayout" Target="../slideLayouts/slideLayout1.xml"/>
{image_rels}
</Relationships>"""


def existing_slide_numbers(names: list[str]) -> list[int]:
    numbers: list[int] = []
    for name in names:
        match = re.fullmatch(r"ppt/slides/slide(\d+)\.xml", name)
        if match:
            numbers.append(int(match.group(1)))
    return sorted(numbers)


def next_relationship_id(root: ET.Element) -> str:
    used: list[int] = []
    for rel in root:
        rel_id = rel.attrib.get("Id", "")
        if rel_id.startswith("rId") and rel_id[3:].isdigit():
            used.append(int(rel_id[3:]))
    return f"rId{max(used, default=0) + 1}"


def add_slide_registration(presentation: ET.Element, pres_rels: ET.Element, slide_number: int, target_name: str) -> None:
    slide_id_list = presentation.find(f"{{{PML}}}sldIdLst")
    if slide_id_list is None:
        slide_id_list = ET.SubElement(presentation, f"{{{PML}}}sldIdLst")
    max_id = max((int(item.attrib.get("id", "255")) for item in slide_id_list), default=255)
    rel_id = next_relationship_id(pres_rels)
    ET.SubElement(
        slide_id_list,
        f"{{{PML}}}sldId",
        {"id": str(max_id + 1), f"{{{REL}}}id": rel_id},
    )
    ET.SubElement(
        pres_rels,
        f"{{{PKG_REL}}}Relationship",
        {
            "Id": rel_id,
            "Type": "http://schemas.openxmlformats.org/officeDocument/2006/relationships/slide",
            "Target": f"slides/slide{slide_number}.xml",
        },
    )


def add_content_type(content_types: ET.Element, slide_number: int) -> None:
    part_name = f"/ppt/slides/slide{slide_number}.xml"
    for child in content_types:
        if child.attrib.get("PartName") == part_name:
            return
    ET.SubElement(
        content_types,
        f"{{{CT}}}Override",
        {
            "PartName": part_name,
            "ContentType": "application/vnd.openxmlformats-officedocument.presentationml.slide+xml",
        },
    )


def build_design_slide(image_path: Path, media_name: str) -> SlideBuilder:
    slide = SlideBuilder("This Is Our New Design", "Exclusive service / food delivery robot design for restaurant operations.")
    slide.image(image_path, 0.55, 1.2, 5.55, 5.1, media_name)
    slide.textbox("Design Highlights", 6.45, 1.25, 5.35, 0.38, size=16, bold=True, color="FFFFFF")
    slide.textbox(
        "• Two tray service structure for food and dish handling.\n"
        "• Compact footprint for restaurant aisles and table-side movement.\n"
        "• OAK-D Pro camera placement for navigation and perception.\n"
        "• RPLidar position for 2D obstacle and wall detection.\n"
        "• Ultrasonic sensors around front, side, and rear zones.\n"
        "• Internal component layout designed for battery, compute, motor control, and safety wiring.",
        6.45,
        1.82,
        5.65,
        2.55,
        size=12,
        color="EAF2F8",
        fill="121A23",
        line="334155",
        radius=True,
    )
    slide.route(["KITCHEN", "TABLE", "COUNTER", "HOME"], 6.55, 4.75, 1.08, 0.36)
    slide.textbox(
        "The design supports the current software workflow: waiter selects table and mode, admin monitors stack health, and the robot navigates using map, sensors, and safety gates.",
        6.45,
        5.62,
        5.65,
        0.75,
        size=11,
        color="FDE68A",
        fill="2A2113",
        line="F59E0B",
        radius=True,
    )
    return slide


def build_conclusion_slide() -> SlideBuilder:
    slide = SlideBuilder("Conclusion", "SN15 Service Bot combines restaurant workflow, robot design, navigation, and admin control into one service platform.")
    slide.textbox(
        "What We Achieved",
        0.75,
        1.35,
        3.6,
        0.35,
        size=16,
        bold=True,
        color="FFFFFF",
    )
    slide.textbox(
        "• Four service modes for table, counter, and kitchen routes.\n"
        "• Waiter panel for daily operation.\n"
        "• Admin panel for launch info, errors, logs, and point assignment.\n"
        "• Sensor-aware navigation using map, RPLidar, OAK depth, costmaps, and safety gates.",
        0.75,
        1.85,
        5.55,
        2.35,
        size=12,
        color="EAF2F8",
        fill="121A23",
        line="334155",
        radius=True,
    )
    slide.textbox(
        "Restaurant Impact",
        6.85,
        1.35,
        3.6,
        0.35,
        size=16,
        bold=True,
        color="FFFFFF",
    )
    slide.textbox(
        "• Reduces repeated walking for staff.\n"
        "• Keeps service routes consistent.\n"
        "• Helps waiters focus more on guests.\n"
        "• Gives admins the tools to diagnose and recover issues quickly.",
        6.85,
        1.85,
        4.95,
        2.35,
        size=12,
        color="EAF2F8",
        fill="10231B",
        line="22C55E",
        radius=True,
    )
    slide.textbox(
        "Next focus: validate map alignment, sensor fusion, obstacle handling, and recovery behavior on the real restaurant floor before production service.",
        1.15,
        5.05,
        10.7,
        0.85,
        size=17,
        bold=True,
        color="FFFFFF",
        fill="12351F",
        line="22C55E",
        radius=True,
        align="ctr",
    )
    return slide


def append_slides(pptx_path: Path, image_path: Path) -> None:
    if not pptx_path.is_file():
        raise FileNotFoundError(pptx_path)
    if not image_path.is_file():
        raise FileNotFoundError(image_path)

    backup = pptx_path.with_suffix(".before_append_backup.pptx")
    shutil.copy2(pptx_path, backup)

    with ZipFile(pptx_path, "r") as zin:
        names = zin.namelist()
        slide_numbers = existing_slide_numbers(names)
        next_slide = max(slide_numbers, default=0) + 1
        design_media_name = f"service_bot_design_{next_slide}.png"
        design_slide = build_design_slide(image_path, design_media_name)
        conclusion_slide = build_conclusion_slide()

        presentation = ET.fromstring(zin.read("ppt/presentation.xml"))
        pres_rels = ET.fromstring(zin.read("ppt/_rels/presentation.xml.rels"))
        content_types = ET.fromstring(zin.read("[Content_Types].xml"))

        add_slide_registration(presentation, pres_rels, next_slide, f"slide{next_slide}.xml")
        add_content_type(content_types, next_slide)
        add_slide_registration(presentation, pres_rels, next_slide + 1, f"slide{next_slide + 1}.xml")
        add_content_type(content_types, next_slide + 1)

        with NamedTemporaryFile("wb", delete=False, suffix=".pptx", dir=str(pptx_path.parent)) as tmp:
            tmp_path = Path(tmp.name)

        try:
            with ZipFile(tmp_path, "w", ZIP_DEFLATED) as zout:
                skip = {
                    "ppt/presentation.xml",
                    "ppt/_rels/presentation.xml.rels",
                    "[Content_Types].xml",
                }
                for name in names:
                    if name in skip:
                        continue
                    zout.writestr(name, zin.read(name))
                zout.writestr("[Content_Types].xml", ET.tostring(content_types, encoding="utf-8", xml_declaration=True))
                zout.writestr("ppt/presentation.xml", ET.tostring(presentation, encoding="utf-8", xml_declaration=True))
                zout.writestr("ppt/_rels/presentation.xml.rels", ET.tostring(pres_rels, encoding="utf-8", xml_declaration=True))
                zout.writestr(f"ppt/slides/slide{next_slide}.xml", design_slide.xml())
                zout.writestr(f"ppt/slides/_rels/slide{next_slide}.xml.rels", design_slide.rels_xml())
                for _, img_path, media_name in design_slide.images:
                    zout.writestr(f"ppt/media/{media_name}", img_path.read_bytes())
                zout.writestr(f"ppt/slides/slide{next_slide + 1}.xml", conclusion_slide.xml())
                zout.writestr(f"ppt/slides/_rels/slide{next_slide + 1}.xml.rels", conclusion_slide.rels_xml())
            tmp_path.replace(pptx_path)
        except Exception:
            tmp_path.unlink(missing_ok=True)
            raise

    print(f"appended slides {next_slide} and {next_slide + 1}")
    print(f"backup: {backup}")


def main() -> None:
    append_slides(
        Path("docs/SN15_Service_Bot_Editable_Overview.pptx"),
        Path("/home/sn15/Pictures/Screenshots/Screenshot from 2026-07-21 16-47-48.png"),
    )


if __name__ == "__main__":
    main()
