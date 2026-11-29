"""Render the editable research manuscript with ReportLab and installed DejaVu fonts."""
import argparse
from html import escape
from pathlib import Path
import re

from PIL import Image as Raster
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Image, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

HERE = Path(__file__).resolve().parent
INK, TEAL, MUTED = "#18303b", "#006b70", "#4b626d"


def markup(raw):
    chunks = []
    for text in re.split(r"(\[[^\]]+\]\([^)]+\)|\*\*.+?\*\*|`[^`]+`)", raw):
        if text.startswith("[") and "](" in text:
            label, target = text[1:-1].split("](", 1)
            if target.startswith("https://"):
                chunks.append(f'<a href="{escape(target, quote=True)}" color="{TEAL}">{escape(label)}</a>')
            else:
                chunks.append(escape(label))
        elif text.startswith("**") and text.endswith("**"):
            chunks.append("<b>" + escape(text[2:-2]) + "</b>")
        elif text.startswith("`") and text.endswith("`"):
            chunks.append('<font name="Code" size="8">' + escape(text[1:-1]) + "</font>")
        else:
            chunks.append(escape(text))
    return "".join(chunks)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--fonts", type=Path, help="Directory with the standard DejaVu TTF families")
    args = p.parse_args()
    fontdir = args.fonts
    if not fontdir:
        import matplotlib
        fontdir = Path(matplotlib.get_data_path()) / "fonts/ttf"
    for name, filename in (("Body","DejaVuSerif"), ("BodyBold","DejaVuSerif-Bold"),
                           ("Display","DejaVuSans"), ("DisplayBold","DejaVuSans-Bold"),
                           ("Code","DejaVuSansMono")):
        pdfmetrics.registerFont(TTFont(name, str(fontdir / (filename + ".ttf"))))
    pdfmetrics.registerFontFamily("Body", normal="Body", bold="BodyBold")
    pdfmetrics.registerFontFamily("Display", normal="Display", bold="DisplayBold")
    doc = SimpleDocTemplate(str(args.output), pagesize=A4, title="Holding still by moving",
                            leftMargin=47, rightMargin=47, topMargin=43, bottomMargin=45)

    def style(name, font, size, leading, color, **kwargs):
        return ParagraphStyle(name, fontName=font, fontSize=size, leading=leading, textColor=color,
                              alignment=TA_LEFT, **kwargs)

    body = style("body","Body",9.4,14,INK,spaceAfter=8)
    heading = style("heading","DisplayBold",14,18,TEAL,spaceBefore=7,spaceAfter=6,keepWithNext=True)
    title = style("title","BodyBold",28,34,INK,spaceAfter=10,keepWithNext=True)
    subtitle = style("subtitle","Display",15,21,INK,spaceAfter=10,keepWithNext=True)
    caption = style("caption","Display",8.3,12,MUTED,spaceAfter=8)
    cell = style("cell","Display",8.2,11,INK)
    flow = []
    for block in re.split(r"\n\s*\n", (HERE / "manuscript.md").read_text(encoding="utf-8").strip()):
        if block == "<!-- page -->":
            flow.append(PageBreak())
        elif block.startswith("#"):
            level, label = block.split(" ", 1)
            flow.append(Paragraph(markup(label), {"#":title,"##":subtitle,"###":heading}[level]))
        elif block.startswith("|"):
            rawrows = [line.strip("|").split("|") for line in block.splitlines()]
            rows = [[Paragraph(markup(t.strip()), cell) for t in row] for row in [rawrows[0], *rawrows[2:]]]
            n = len(rows[0]); width = doc.width - 12
            widths = [width*.49, *[width*.51/(n-1)]*(n-1)] if n==3 else [width/n]*n
            table = Table(rows, colWidths=widths, repeatRows=1)
            table.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),colors.HexColor("#dbeceb")),
                ("ROWBACKGROUNDS",(0,1),(-1,-1),[colors.white,colors.HexColor("#f2f6f5")]),
                ("VALIGN",(0,0),(-1,-1),"MIDDLE"),("LEFTPADDING",(0,0),(-1,-1),6),
                ("RIGHTPADDING",(0,0),(-1,-1),5),("TOPPADDING",(0,0),(-1,-1),4),
                ("BOTTOMPADDING",(0,0),(-1,-1),4)]))
            flow.extend([table, Spacer(1,8)])
        elif block.startswith("!["):
            source = HERE / block.split("](",1)[1][:-1]
            with Raster.open(source) as image:
                w,h = image.size
            width = doc.width - 12
            flow.append(Image(str(source), width, width*h/w))
        else:
            small = block.startswith(("Research manuscript", "**Figure "))
            flow.append(Paragraph(markup(block.replace("\n"," ")), caption if small else body))

    def footer(canvas, document):
        canvas.saveState()
        canvas.setStrokeColor(colors.HexColor("#c8d6d8"))
        canvas.line(47,33,A4[0]-47,33)
        canvas.setFont("Display",7.5)
        canvas.setFillColor(colors.HexColor(MUTED))
        canvas.drawString(47,19,"Holding still by moving  ·  Research manuscript")
        canvas.drawRightString(A4[0]-47,19,str(document.page))
        canvas.restoreState()

    doc.build(flow,onFirstPage=footer,onLaterPages=footer)


if __name__ == "__main__":
    main()
