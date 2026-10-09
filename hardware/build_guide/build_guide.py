"""Generate the HuitzilinReflex hardware build guide PDF.

    pip install reportlab
    python hardware/build_guide/build_guide.py [out.pdf]

Writes next to this script by default; the PDF is a build product and is not
tracked. The parts list lives in bom.py. Fonts are read from C:/Windows/Fonts,
so this runs on Windows as written.
"""
import pathlib
import sys

from reportlab.graphics.shapes import Drawing, Line, Rect, String
from reportlab.lib import colors
from reportlab.lib.enums import TA_LEFT
from reportlab.lib.pagesizes import letter
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import inch
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (KeepTogether, PageBreak, Paragraph, Preformatted,
                                SimpleDocTemplate, Spacer, Table, TableStyle)

from bom import BOM, BOM_COUNT, BOM_TOTAL

DEFAULT_OUT = pathlib.Path(__file__).with_name("HuitzilinReflex_Hardware_Build_Guide.pdf")

FONTS = "C:/Windows/Fonts/"
pdfmetrics.registerFont(TTFont("Sans", FONTS + "segoeui.ttf"))
pdfmetrics.registerFont(TTFont("Sans-Bold", FONTS + "segoeuib.ttf"))
pdfmetrics.registerFont(TTFont("Sans-Italic", FONTS + "segoeuii.ttf"))
pdfmetrics.registerFont(TTFont("Mono", FONTS + "consola.ttf"))
pdfmetrics.registerFontFamily("Sans", normal="Sans", bold="Sans-Bold",
                              italic="Sans-Italic", boldItalic="Sans-Bold")

INK = colors.HexColor("#1d2330")
MUTED = colors.HexColor("#5b6475")
ACCENT = colors.HexColor("#0f6e6e")
POWER = colors.HexColor("#c0392b")
SIGNAL = colors.HexColor("#2463b0")
RULE = colors.HexColor("#d5d9e0")
SHADE = colors.HexColor("#f2f4f7")
WARN_BG = colors.HexColor("#fff4e5")
WARN_EDGE = colors.HexColor("#e08a00")

body = ParagraphStyle("body", fontName="Sans", fontSize=9.5, leading=13.5,
                      textColor=INK, spaceAfter=5)
small = ParagraphStyle("small", parent=body, fontSize=8.5, leading=11.5, spaceAfter=0)
cell = ParagraphStyle("cell", parent=body, fontSize=8.5, leading=11, spaceAfter=0)
head = ParagraphStyle("head", parent=cell, fontName="Sans-Bold", textColor=colors.white)
h1 = ParagraphStyle("h1", fontName="Sans-Bold", fontSize=15, leading=19,
                    textColor=ACCENT, spaceBefore=10, spaceAfter=6)
h2 = ParagraphStyle("h2", fontName="Sans-Bold", fontSize=11.5, leading=15,
                    textColor=INK, spaceBefore=8, spaceAfter=4)
title = ParagraphStyle("title", fontName="Sans-Bold", fontSize=24, leading=29,
                       textColor=INK, alignment=TA_LEFT)
subtitle = ParagraphStyle("subtitle", fontName="Sans", fontSize=12, leading=16,
                          textColor=MUTED)
bullet = ParagraphStyle("bullet", parent=body, leftIndent=14, bulletIndent=3,
                        spaceAfter=3)
code = ParagraphStyle("code", fontName="Mono", fontSize=8, leading=10.5,
                      textColor=INK, backColor=SHADE, borderPadding=(5, 6, 5, 6),
                      leftIndent=6, rightIndent=6, spaceBefore=3, spaceAfter=8)

CONTENT_W = 7.0 * inch


def p(text, style=body):
    return Paragraph(text, style)


def bullets(items):
    return [Paragraph(t, bullet, bulletText="\u2022") for t in items]


def steps(items):
    return [Paragraph(t, bullet, bulletText=f"{i}.") for i, t in enumerate(items, 1)]


def cmd(text):
    return Preformatted(text.strip("\n"), code)


def table(rows, widths, header=True, zebra=True, bold_last=False):
    data = [[Paragraph(c, head if (header and r == 0) else cell) for c in row]
            for r, row in enumerate(rows)]
    t = Table(data, colWidths=widths, repeatRows=1 if header else 0)
    style = [
        ("VALIGN", (0, 0), (-1, -1), "TOP"),
        ("LEFTPADDING", (0, 0), (-1, -1), 5),
        ("RIGHTPADDING", (0, 0), (-1, -1), 5),
        ("TOPPADDING", (0, 0), (-1, -1), 3.5),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5),
        ("LINEBELOW", (0, 0), (-1, -1), 0.4, RULE),
    ]
    if header:
        style.append(("BACKGROUND", (0, 0), (-1, 0), ACCENT))
    if zebra:
        for r in range(2 if header else 1, len(rows), 2):
            style.append(("BACKGROUND", (0, r), (-1, r), SHADE))
    if bold_last:
        style.append(("LINEABOVE", (0, -1), (-1, -1), 1, INK))
    t.setStyle(TableStyle(style))
    return t


def callout(text, label="Important"):
    inner = Paragraph(f"<b>{label}.</b> {text}", body)
    t = Table([[inner]], colWidths=[CONTENT_W])
    t.setStyle(TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), WARN_BG),
        ("LINEBEFORE", (0, 0), (0, -1), 3, WARN_EDGE),
        ("LEFTPADDING", (0, 0), (-1, -1), 9),
        ("RIGHTPADDING", (0, 0), (-1, -1), 9),
        ("TOPPADDING", (0, 0), (-1, -1), 6),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 2),
    ]))
    return KeepTogether([Spacer(1, 3), t, Spacer(1, 7)])


# ---------------------------------------------------------------- diagram

def box(d, x, y, w, h, lines, fill=colors.white, edge=INK):
    d.add(Rect(x, y, w, h, rx=4, ry=4, fillColor=fill, strokeColor=edge,
               strokeWidth=0.9))
    n = len(lines)
    top = y + h / 2 + (n - 1) * 5.5
    for i, text in enumerate(lines):
        font, size = ("Sans-Bold", 8.5) if i == 0 else ("Sans", 7.2)
        d.add(String(x + w / 2, top - i * 11 - 3, text, fontName=font,
                     fontSize=size, fillColor=INK, textAnchor="middle"))


def wire(d, pts, color, dashed=False, label=None, at=None):
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        ln = Line(x1, y1, x2, y2, strokeColor=color, strokeWidth=1.6)
        if dashed:
            ln.strokeDashArray = [3, 2]
        d.add(ln)
    if label:
        d.add(String(at[0], at[1], label, fontName="Sans", fontSize=6.8,
                     fillColor=color))


def system_diagram():
    d = Drawing(CONTENT_W, 300)
    box(d, 8, 196, 108, 48, ["6S LiPo", "CNHL 1300 mAh, XT60", "22.2 V nom / 25.2 V full"],
        fill=colors.HexColor("#fdecea"))
    box(d, 178, 214, 156, 52, ["MicoAir H743 V2 AIO", "ArduPilot flight controller",
                                "+ 4-in-1 45 A ESC"], fill=colors.HexColor("#e8f1fb"))
    box(d, 392, 236, 104, 34, ["4x SPEEDX2 2105.5", "motors, ducted props"])
    box(d, 392, 192, 104, 30, ["ELRS receiver", "(pre-installed)"])
    box(d, 8, 104, 108, 48, ["Pololu D24V50F5", "6S -> 5 V / 5 A", "step-down"],
        fill=colors.HexColor("#fdecea"))
    box(d, 178, 92, 156, 58, ["Raspberry Pi 5 (4 GB)", "+ Active Cooler, 64 GB SD",
                               "Ubuntu 24.04 + ROS 2"], fill=colors.HexColor("#e7f4ef"))
    box(d, 392, 136, 104, 34, ["OAK-D Lite", "stereo depth camera"])
    box(d, 120, 12, 86, 38, ["74AHCT125", "3.3 -> 5 V shifter", "(NOT YET BOUGHT)"],
        fill=WARN_BG, edge=WARN_EDGE)
    box(d, 226, 12, 84, 38, ["WS2812B strip", "8 LEDs, 5 V"])
    box(d, 330, 12, 58, 38, ["NPN switch", "+ base resistor"])
    box(d, 406, 12, 90, 38, ["Piezo siren", "2-12 V, 120 dB"])

    # power (red)
    wire(d, [(116, 228), (148, 228), (148, 246), (178, 246)], POWER,
         label="battery leads", at=(119, 218))
    wire(d, [(62, 196), (62, 152)], POWER, label="raw VBAT tap", at=(66, 172))
    wire(d, [(116, 128), (178, 128)], POWER, label="5 V -> pins 2/4", at=(120, 132))
    d.add(String(120, 119, "GND -> pin 6", fontName="Sans", fontSize=6.8, fillColor=POWER))
    wire(d, [(334, 253), (392, 253)], POWER, label="3 phases x 4", at=(338, 257))
    wire(d, [(62, 104), (62, 31), (120, 31)], POWER, dashed=True)
    for i, text in enumerate(["5 V rail to", "shifter VCC", "+ strip +5 V"]):
        d.add(String(8, 78 - i * 9, text, fontName="Sans", fontSize=6.8, fillColor=POWER))
    # signal (blue)
    wire(d, [(392, 207), (364, 207), (364, 230), (334, 230)], SIGNAL,
         label="CRSF serial", at=(342, 196))
    wire(d, [(256, 150), (256, 214)], SIGNAL, label="USB (MAVLink)", at=(260, 180))
    wire(d, [(334, 118), (364, 118), (364, 153), (392, 153)], SIGNAL,
         label="USB 3 (blue port)", at=(338, 107))
    wire(d, [(196, 92), (196, 50)], SIGNAL, label="GPIO10 / pin 19", at=(200, 70))
    wire(d, [(206, 31), (226, 31)], SIGNAL)
    wire(d, [(312, 92), (312, 70), (359, 70), (359, 50)], SIGNAL,
         label="GPIO17 / pin 11", at=(316, 74))
    wire(d, [(388, 31), (406, 31)], SIGNAL)

    # legend
    d.add(Line(400, 292, 418, 292, strokeColor=POWER, strokeWidth=1.6))
    d.add(String(422, 289, "power", fontName="Sans", fontSize=7, fillColor=INK))
    d.add(Line(454, 292, 472, 292, strokeColor=SIGNAL, strokeWidth=1.6))
    d.add(String(476, 289, "signal", fontName="Sans", fontSize=7, fillColor=INK))
    return d


# ---------------------------------------------------------------- content



def bom_table():
    lines = [item for _, items in BOM for item in items]
    total = sum(float(price) for _, _, _, price, _ in lines)
    assert f"${total:,.2f}" == BOM_TOTAL, f"BOM sums to {total:.2f}, not {BOM_TOTAL}"
    assert len(lines) == BOM_COUNT, f"{len(lines)} lines, not {BOM_COUNT}"
    rows = [["Item", "Qty", "Source", "Price", "Role"]]
    group_rows = []
    for group, items in BOM:
        group_rows.append(len(rows))
        rows.append([f"<b>{group}</b>", "", "", "", ""])
        for name, qty, source, price, role in items:
            rows.append([name, qty, source, f"${price}", role])
    rows.append([f"<b>{BOM_COUNT} items, item prices before tax and shipping "
                 "(ordered June 2026)</b>", "", "", f"<b>{BOM_TOTAL}</b>", ""])
    t = table(rows, [2.45 * inch, 0.7 * inch, 1.15 * inch, 0.72 * inch, 1.98 * inch],
              zebra=False, bold_last=True)
    extra = [("SPAN", (0, -1), (2, -1)),
             ("TOPPADDING", (0, 1), (-1, -1), 2.5),
             ("BOTTOMPADDING", (0, 1), (-1, -1), 2.5)]
    for r in group_rows:
        extra += [("SPAN", (0, r), (-1, r)), ("BACKGROUND", (0, r), (-1, r), SHADE),
                  ("TOPPADDING", (0, r), (-1, r), 5)]
    t.setStyle(TableStyle(extra))
    return t


def intro():
    s = [Spacer(1, 0.5 * inch),
         p("HuitzilinReflex", title),
         p("Hardware build &amp; bench bring-up guide", subtitle),
         Spacer(1, 6),
         p("For the CE/ME build team &nbsp;\u00b7&nbsp; 9 October 2026", small),
         Spacer(1, 14),
         p("What this is", h1),
         p("HuitzilinReflex is a 3.5\" ducted micro-quadrotor that patrols an area, warns with "
           "lights and a siren, and is designed to dodge incoming projectiles using an onboard "
           "stereo depth camera. The ducts fully enclose the props, which is what makes rapid "
           "evasion testing physically safe."),
         p("<b>Where it stands.</b> All of the software is written and has been tested in "
           "simulation (Gazebo + ArduPilot SITL + ROS 2). <b>None of it has run on the real "
           "aircraft yet.</b> This guide is everything that has to happen physically: the "
           "board swap, power, mounting, payload wiring and six props-off bench tests. Treat "
           "every performance number you may have heard as a simulation result, not something "
           "this airframe has done."),
         p("<b>The rule for the whole bench phase: props off.</b> Battery disconnected for any "
           "soldering. Kill switch in hand for anything powered. Props go on only after the "
           "bench stages pass, and then held down first.")]
    s.append(callout(
        "The aircraft can be built and bench-tested, but <b>it cannot fly autonomously yet</b>. "
        "We bought no GPS and no optical-flow sensor, and ArduPilot needs a position source for "
        "position control, the geofence, LOITER and return-to-launch. Picking one is the first "
        "open decision (last page). The bench stages do not need it.", "Flight blocker"))
    s += [PageBreak(), p("System overview", h1),
          p("Red is power, blue is signal. The 6S pack feeds the flight controller directly and "
            "feeds the Pi through its own regulator, never through the flight controller's "
            "regulated outputs."),
          system_diagram(),
          Spacer(1, 4),
          p("The flight controller talks to the Pi over USB. On the Pi, a program called "
            "mavlink-router owns that USB port and shares the link with the software, so the "
            "configuration tested in simulation runs unchanged on the aircraft.", small)]
    return s


def purchases():
    s = [PageBreak(), p("Parts list (what you are receiving)", h1),
         p("Grouped by subsystem. The Role column is what each part does in this build."),
         bom_table(), Spacer(1, 8),
         KeepTogether([p("Still to buy or decide", h2), table([
             ["Item", "Status", "Why it matters"],
             ["74AHCT125 level shifter (3.3 V to 5 V)", "<b>Not purchased</b>",
              "The Pi's 3.3 V data line is out of spec for the WS2812B's 5 V logic. Without "
              "it the strip may not light; the software reports \"payload degraded\"."],
             ["Position source: GPS (outdoor) or optical flow + rangefinder (indoor / net)",
              "<b>Undecided</b>", "Blocks every flight, not the bench. See the last page."],
             ["USB 3 cable for the OAK-D (USB-C to USB-A, 3.1 Gen 2)", "<b>Kept back</b>",
              "The one bought for this stays with Jordan. A USB 2 cable throttles the "
              "camera's depth stream, so it must be USB 3."],
             ["USB-C data cable for the flight controller", "Check you have one",
              "Pi to FC link and firmware flashing. Not in the parts list."],
             ["DJI FPV goggles", "Optional",
              "Only for manual FPV flying with the RunCam Wasp. Line-of-sight flying "
              "needs nothing."],
         ], [2.3 * inch, 1.05 * inch, 3.65 * inch])]),
         Spacer(1, 6), p("Proposed upgrade (not purchased)", h2),
         p("Replace the OAK-D Lite with a stereo pair of e-con See3CAM_20CUG global-shutter mono "
           "cameras ($89 and 13.5 g each) on matched 10 mm M12 lenses, on a rigid, thermally "
           "stable baseline bar. About $218 net and roughly 15 g lighter. Simulation says this "
           "is what the 20 m/s dodge objective needs: the OAK-D Lite's ~3.4 m of reach limits "
           "the aircraft to dodging throws of about 3.2 m/s. Build with the OAK-D Lite first; "
           "a mount designed with a future baseline bar in mind is a bonus.")]
    return s


def fc_steps():
    s = [PageBreak(), p("Step 1 \u2014 Flight controller swap", h1),
         p("The stock GEP F722 board runs Betaflight only and cannot run ArduPilot. The MicoAir "
           "H743 V2 AIO is a like-for-like replacement: same 25.5 x 25.5 mm mount, same 45 A "
           "rating, and the ESC is built in. This is the one fabrication step in the build. "
           "If fine-pitch soldering is not comfortable, an FPV shop can do it.")]
    s += steps([
        "<b>Battery disconnected.</b> Photograph the stock wiring from several angles before "
        "touching anything: 4 motors (3 phase wires each), battery leads, HD-VTX/camera plug, "
        "ELRS receiver plug. Once it is off, those photos are the only reference.",
        "Remove the F722, mount the H743 on the same standoffs, keeping the same motor-to-corner "
        "mapping as the stock board.",
        "Solder the 12 motor phase wires and the battery leads, and reconnect the VTX/camera "
        "and the ELRS receiver.",
        "With the multimeter, check every joint for shorts across adjacent ESC pads and between "
        "battery + and -. Do this before the first power-up, every time.",
    ])
    s += [p("Step 2 \u2014 Firmware, parameters, radio", h1)]
    s += steps([
        "Flash ArduCopter (4.5 or later, H7 target) over the H743's USB-C port.",
        "Load the parameter file <font face='Mono'>src/huitzilin_sim/params/hw_frame.parm</font> "
        "from the repo in QGroundControl (Parameters, Load from file). It sets the frame type, "
        "geofence, failsafes and kill switch. <b>Load the file; never type these in by hand.</b> "
        "Half of them are safety parameters.",
        "QGroundControl motor test, <b>props off</b>: check the order and spin direction for "
        "quad-X. Fix a backward motor by swapping any two of its three phase wires, not in "
        "firmware.",
        "Accelerometer six-position calibration.",
        "Set the RC input to ELRS (CRSF) and bind the RadioMaster Pocket (2x 18650 cells "
        "installed).",
        "Put the kill switch on channel 7 on a <b>dedicated momentary switch</b>, never a "
        "shared or mode switch (<font face='Mono'>RC7_OPTION 31</font> is already in the "
        "parameter file).",
    ])
    s += [p("What the parameter file pins", h2),
          table([
              ["Parameter", "Value", "Meaning"],
              ["FRAME_CLASS / FRAME_TYPE", "1 / 1", "Quad, X. Class 0 arms and spins but "
               "produces no lift, silently."],
              ["FENCE_ENABLE / TYPE", "1 / 3", "Geofence on: circle + altitude"],
              ["FENCE_RADIUS", "10", "10 m from launch point (metres)"],
              ["FENCE_ALT_MAX", "5", "5 m ceiling (metres)"],
              ["FENCE_ACTION", "1", "Return to launch on breach"],
              ["RTL_ALT", "400", "4 m. This one is in <b>centimetres</b>; the default 15 m "
               "would climb through the 5 m fence"],
              ["FS_THR_ENABLE", "1", "RC link-loss failsafe"],
              ["BATT_FS_LOW_ACT", "2", "Low battery: return to launch"],
              ["RC7_OPTION", "31", "Channel 7 = motor emergency stop"],
              ["FS_GCS_ENABLE", "1", "Pi stops talking: failsafe"],
          ], [1.9 * inch, 0.8 * inch, 4.3 * inch])]
    return s


def power_and_mech():
    s = [PageBreak(), p("Step 3 \u2014 Pi power", h1),
         p("The Pi 5 can spike to 5 V / 5 A under load and must never draw from the flight "
           "controller's rail.")]
    s += steps([
        "Pololu D24V50F5 input: raw battery voltage, tapped at the battery leads / FC VBAT input "
        "pads. Never from any of the FC's regulated outputs. (6S tops out at 25.2 V, inside the "
        "regulator's input range.)",
        "Before connecting the Pi: power the regulator and <b>measure 5.0\u20135.2 V</b> at its "
        "output.",
        "Output to the Pi's GPIO header: +5 V to pin 2 or 4, GND to pin 6.",
        "Powering through the header bypasses USB-C power negotiation, so the Pi's boot config "
        "needs <font face='Mono'>usb_max_current_enable=1</font> (Step 6). Without it the Pi "
        "throttles its USB ports and the camera starves.",
        "For bench work with no battery, keep using the 27 W USB-C supply instead.",
    ])
    s += [p("Step 4 \u2014 Mechanical: mounting and weight", h1),
          p("There is no CAD for the companion mount yet. This is the main open design task for "
            "the ME side. Requirements as the software sees them:")]
    s += bullets([
        "<b>OAK-D Lite faces forward</b>, level with the body. Its nominal position in the "
        "software is <b>100 mm forward of body centre, centred laterally, 20 mm above</b>. That "
        "number is a placeholder, not a measurement: build what works, then <b>measure the real "
        "X / Y / Z offset</b> of the camera from the body centre and send it back so it can be "
        "entered.",
        "<b>Rigid.</b> Stereo depth is sensitive to the camera moving relative to the frame. "
        "Vibration and flex show up directly as noise in the depth data.",
        "Pi 5 + Active Cooler on M2.5 nylon standoffs, with airflow to the cooler and clear of "
        "the ducts and prop wash.",
        "Cable runs for USB 3 (Pi to OAK-D), USB-C (Pi to FC), the 5 V feed, and the "
        "LED/siren wiring. Nothing near the props.",
        "<b>Payload weight budget: 200 g maximum</b> over the stock airframe (requirement "
        "REQ-09). Only the OAK-D Lite's 61 g is documented; weigh everything else and keep the "
        "centre of gravity near the motor centre.",
    ])
    s += [Spacer(1, 4), table([
        ["Added part", "Mass (g)"],
        ["OAK-D Lite", "61 (spec)"],
        ["Raspberry Pi 5 + Active Cooler + microSD", "weigh"],
        ["Pololu regulator + wiring", "weigh"],
        ["Mounts, standoffs, fasteners", "weigh"],
        ["WS2812B strip (8 LEDs) + level shifter", "weigh"],
        ["Siren + transistor board", "weigh"],
        ["<b>Total (must be \u2264 200 g)</b>", ""],
    ], [4.6 * inch, 2.4 * inch], bold_last=True)]
    return s


def payload_and_pi():
    s = [PageBreak(), p("Step 5 \u2014 Payload wiring", h1),
         p("Both are a safety signal: they announce that the aircraft thinks it is under "
           "threat. The software holds each on for at least 0.5 s, caps the siren at 5 s, and "
           "shuts both off within 3 s if the software stops talking."),
         table([
             ["Signal", "Pi GPIO", "Header pin", "Goes to"],
             ["+5 V in (from Pololu)", "\u2014", "2 or 4", "Pi power"],
             ["GND", "\u2014", "6 (or any GND)", "Common ground for everything"],
             ["LED data", "GPIO 10 (SPI0 MOSI)", "19", "74AHCT125 input, then strip DIN"],
             ["Siren control", "GPIO 17", "11", "NPN transistor base (through resistor)"],
         ], [1.6 * inch, 1.6 * inch, 1.1 * inch, 2.7 * inch]),
         p("LED strip", h2)]
    s += bullets([
        "Cut the strip to <b>8 LEDs</b> (the software drives 8).",
        "74AHCT125: VCC (pin 14) to 5 V, GND (pin 7) to ground, 1OE (pin 1) to ground to "
        "enable it, 1A (pin 2) from GPIO 10, 1Y (pin 3) to the strip's DIN. Tie the unused "
        "inputs to ground.",
        "Strip +5 V and GND from the Pololu 5 V rail.",
        "<i>Suggested, not yet in the design:</i> a ~330 \u03a9 resistor in series with DIN and "
        "a ~470 \u00b5F capacitor across the strip's power, the usual WS2812B protection.",
    ])
    s += [p("Siren", h2)]
    s += bullets([
        "<b>Never drive it straight off a GPIO pin.</b> Use an NPN low-side switch: siren + to "
        "supply, siren - to collector, emitter to ground, GPIO 17 to the base through a resistor "
        "(about 1 k\u03a9 is typical; a 2N2222/S8050-class part from the component kit).",
        "Ground must be common with the Pi.",
        "<b>Open question:</b> siren supply voltage. It is rated 2\u201312 V and only reaches "
        "120 dB at 12 V. The 5 V rail is the simple choice and will be quieter; 12 V needs "
        "another supply. Your call.",
    ])
    s += [p("Step 6 \u2014 Pi setup (software side, once)", h1),
          p("Whoever has the keyboard does this; the exact copy-paste commands are in "
            "<font face='Mono'>docs/HARDWARE.md</font> section 3. In short: Ubuntu Server 24.04 "
            "(64-bit) on the microSD, ROS 2 Jazzy, clone and build the workspace, install the "
            "udev rule, build and enable mavlink-router, and put the flight controller's "
            "<font face='Mono'>/dev/serial/by-id/</font> name into its config. Two boot-config "
            "lines matter physically:"),
          cmd("""
# /boot/firmware/config.txt, then reboot
usb_max_current_enable=1    # Pi on GPIO power: don't throttle USB (camera)
dtparam=spi=on              # enable SPI for the LED strip
"""),
          p("Then run the preflight checklist. It never blocks; it lists warnings (FC heartbeat, "
            "parameter readback, OAK-D on a 5000M USB-3 link, throttling, SPI/GPIO access):"),
          cmd("cd ~/huitzilin_ws && ./scripts/preflight_hw.sh")]
    return s


def bench():
    s = [PageBreak(), p("Step 7 \u2014 Bench stages (props off)", h1),
         p("Six stages, each adding one thing to the last. Do them in order and do not move on "
           "from a failed one. The software person starts each launch; the pass condition is "
           "what you watch for."),
         table([
             ["Stage", "What you do", "Pass when"],
             ["<b>1. FC link</b>",
              "FC on USB to the Pi, launch stage 1. Then unplug the FC's USB.",
              "Status shows armed, mode and battery voltage. After unplugging, the link age "
              "climbs and odometry stops within 1 s."],
             ["<b>2. Parameters</b>",
              "Run the parameter readback against <font face='Mono'>hw_frame.parm</font>.",
              "Every value matches. On any mismatch, reload the file; don't fix values by "
              "hand."],
             ["<b>3. RC + kill switch</b>",
              "Flip the kill switch; watch channel 7 in QGroundControl's radio page. Then cut "
              "the receiver's power.",
              "Channel 7 moves. Pulling receiver power fires the RC failsafe."],
             ["<b>4. Payload</b>",
              "Disarmed. Send one test alarm.",
              "Strip goes orange, siren sounds for at least 0.5 s, both clear within ~3 s. "
              "\"payload degraded\" in the log names the missing piece."],
             ["<b>5. Camera</b>",
              "OAK-D on the Pi's blue USB 3 port, launch with the camera.",
              "Point cloud streams. <b>Record the delivered rate and resolution</b>; the "
              "simulation assumed 15 Hz at 640x480. Measure and report the mount offset."],
             ["<b>6. Full stack, armed</b>",
              "Arm from the transmitter, then one at a time: (a) unplug the OAK-D; (b) stop "
              "the software, with QGroundControl disconnected first; (c) flip the kill switch.",
              "(a) sensor-dropout failsafe within 1 s; (b) FC's ground-station failsafe fires; "
              "(c) <b>motors stop immediately</b>."],
         ], [1.15 * inch, 2.75 * inch, 3.1 * inch]),
         Spacer(1, 6), p("Commands for the software person:", small),
         cmd("""
ros2 launch huitzilin_perception hardware.launch.py                    # stage 1
ros2 topic echo /huitzilin/state --full-length
./scripts/hw_param_readback.py                                         # stage 2
ros2 topic pub --once /payload/alarm std_msgs/msg/Bool '{data: true}'  # stage 4
ros2 launch huitzilin_perception hardware.launch.py with_camera:=true  # stage 5
ros2 topic hz /oak/points
ros2 launch huitzilin_perception hardware.launch.py \\
    with_camera:=true with_evasion:=true                               # stage 6
""")]
    s.append(callout(
        "In stage 6 the software requests LOITER and return-to-launch on a fault. With no "
        "position source the flight controller refuses those and lands instead. That is "
        "expected on the bench. Separately, the software changes flight mode the moment the "
        "FC reports armed, so <b>any manual RC flight must be launched with "
        "<font face='Mono'>with_supervisor:=false</font></b>.", "Expected behaviour"))
    s += [p("After the bench", h1)]
    s += steps([
        "<b>Choose and fit a position source</b> (next page). No flight before this.",
        "Props on, aircraft held down: static throttle-up.",
        "Hardware-in-the-loop testing, then a tethered hover.",
        "Incremental real flight <b>inside a netted enclosure</b>, with soft projectiles only.",
        "Before any outdoor flight: FAA registration, Remote ID verified with a receiver app, "
        "and the site checked against controlled airspace.",
    ])
    return s


def decisions_and_safety():
    s = [PageBreak(), p("Open decisions \u2014 where your help is wanted", h1),
         table([
             ["Decision", "Options / notes"],
             ["<b>Position source</b> (blocks flight)",
              "GPS for outdoor; optical flow + rangefinder for indoor / netted enclosure. "
              "Indoor testing in a net is the plan, which points at flow + rangefinder. Its "
              "parameters then get added to the parameter file with a test."],
             ["<b>Companion + camera mount</b>",
              "No CAD exists. Rigid, forward-facing camera; Pi cooled and clear of ducts; "
              "\u2264 200 g total payload. Report the measured camera offset."],
             ["<b>Siren supply voltage</b>",
              "5 V rail (simple, quieter) or a 12 V supply (full 120 dB, more parts)."],
             ["<b>Level shifter</b>", "Buy a 74AHCT125 (DIP or breakout)."],
             ["<b>Vibration isolation</b>",
              "Whether the camera or Pi mount needs damping; unknown until the motors run."],
             ["<b>Camera upgrade</b>",
              "Optional later step (parts-list page). A mount that could take a stereo baseline bar "
              "would save a redesign."],
         ], [2.0 * inch, 5.0 * inch]),
         p("Safety rules (binding)", h1)]
    s += bullets([
        "Props off on the bench, always. Battery disconnected for soldering.",
        "Kill switch in hand for every powered test; thumb on it whenever armed. It must be "
        "wired and bench-tested (stages 3 and 6) before any powered flight.",
        "Abort: unexpected flight path or loss of line of sight, hit the kill switch. Anyone "
        "enters the test area, land immediately. Payload malfunction: land, props off, inspect.",
        "Projectile testing only inside netting, soft projectiles only.",
        "LiPos (22.2 V nominal, 25.2 V full, very high current) are the main hazard. Charge "
        "only on the ISDT in balance mode, inside the Zeee bag, on a non-flammable surface, "
        "never unattended. Store and transport at storage charge (about 3.8 V per cell; the "
        "charger has a storage mode). Retire any pack that is puffed, dented, or has a damaged "
        "XT60 lead or balance plug.",
        "18650 cells in a case or holder, never loose where the terminals can short.",
        "The ducts make blade contact safe. They do not make a flyaway safe. The enclosure and "
        "the kill switch do.",
        "Camera: depth data only by default, never pointed at anyone who hasn't consented. No "
        "face or person identification of any kind; that is a permanent non-goal.",
    ])
    s += [Spacer(1, 8),
          p("Full references in the repo: <font face='Mono'>docs/HARDWARE.md</font> (bring-up "
            "runbook), <font face='Mono'>HuitzilinReflex_v2.md</font> (BOM and avionics notes), "
            "<font face='Mono'>docs/SAFETY_CASE.md</font> (safety and legal rules), "
            "<font face='Mono'>docs/frames.md</font> (coordinate frames and camera offset).",
            small)]
    return s


def on_page(canvas, doc):
    canvas.saveState()
    canvas.setFont("Sans", 7.5)
    canvas.setFillColor(MUTED)
    canvas.drawString(0.75 * inch, 0.5 * inch, "HuitzilinReflex \u2014 hardware build guide")
    canvas.drawRightString(7.75 * inch, 0.5 * inch, f"{doc.page}")
    canvas.setStrokeColor(RULE)
    canvas.line(0.75 * inch, 0.62 * inch, 7.75 * inch, 0.62 * inch)
    canvas.restoreState()


def main(out):
    doc = SimpleDocTemplate(out, pagesize=letter, leftMargin=0.75 * inch,
                            rightMargin=0.75 * inch, topMargin=0.7 * inch,
                            bottomMargin=0.8 * inch,
                            title="HuitzilinReflex Hardware Build Guide",
                            author="jordanen522")
    story = (intro() + purchases() + fc_steps() + power_and_mech() + payload_and_pi()
             + bench() + decisions_and_safety())
    doc.build(story, onFirstPage=on_page, onLaterPages=on_page)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else str(DEFAULT_OUT))
