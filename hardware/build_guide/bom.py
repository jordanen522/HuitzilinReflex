"""Bill of materials for the hardware build guide -- plain data, no reportlab.

BOM is the kit handed to the builders, so its total is the one the PDF prints.
KEPT_BACK is bought but not in that kit. Together they are everything
purchased, which is what HuitzilinReflex_v2.md Appendix A lists;
test_bom.py fails if the two documents disagree.
"""

BOM = [
    ("Drone & radio", [
        ("GEPRC CineLog35 V2 3.5\" 6S cinewhoop, ELRS 2.4 GHz, RunCam Wasp", "1", "GetFPV",
         "315.99", "Airframe: ducted, 142 mm wheelbase, motors, props, ELRS receiver"),
        ("MicoAir H743 V2 AIO flight controller + 45 A AM32 ESC, 25x25 mm", "1", "Pyrodrone",
         "104.99", "Replaces the stock F722 (Betaflight-only)"),
        ("RadioMaster Pocket transmitter, Hall gimbals, ELRS, Mode 2", "1", "Amazon",
         "79.99", "Manual control + kill switch"),
        ("CNHL 1300 mAh 130C 6S LiPo, XT60", "2 (one 2-pack)", "Amazon", "62.99",
         "Flight batteries"),
    ]),
    ("Compute & vision", [
        ("Raspberry Pi 5, 4 GB", "1", "Adafruit", "130.00", "Companion computer"),
        ("Official Raspberry Pi 5 Active Cooler", "1", "Adafruit", "13.50", "Pi cooling"),
        ("Raspberry Pi 27 W USB-C power supply", "1", "Amazon", "23.99", "Pi bench power"),
        ("SanDisk 64 GB Extreme microSD", "1", "Amazon", "31.99", "Pi OS + logs"),
        ("Luxonis OAK-D Lite, fixed-focus", "1", "Luxonis", "169.00",
         "Stereo depth camera (61 g)"),
    ]),
    ("Power & batteries", [
        ("ISDT 608AC LiPo balance charger, XT60", "1", "Amazon", "59.99", "LiPo charging"),
        ("Pololu 5 V 5 A step-down regulator (D24V50F5)", "1", "Amazon", "37.99",
         "Pi flight power from 6S"),
        ("Zeee fireproof LiPo storage bag", "1", "Amazon", "12.74", "Charging + storage"),
        ("Samsung 30Q 18650 3000 mAh 15 A", "2", "18650BatteryStore", "13.98",
         "Transmitter batteries"),
    ]),
    ("Electronics & prototyping", [
        ("MOGAOPI 1390-piece component kit", "1", "Amazon", "25.99",
         "Transistor, resistors, caps for payload"),
        ("60 W soldering iron kit with multimeter", "1", "Amazon", "16.99",
         "FC swap, payload wiring, continuity checks"),
        ("BTF-LIGHTING WS2812B LED strip, 1 m, 144 LEDs", "1", "Amazon", "16.99",
         "Warning lights (cut to 8 LEDs)"),
        ("Piezo buzzer / siren, 120 dB (2-12 V)", "1", "Amazon", "9.99", "Warning siren"),
        ("COMRUN M2.5 nylon standoff kit, 350 pcs", "1", "Amazon", "9.99",
         "Pi / camera mounting"),
        ("ELEGOO 120-piece Dupont jumper wires", "1", "Amazon", "6.98", "Bench wiring"),
    ]),
    ("Misc", [
        ("IMEASON 16 GB USB flash drive", "1", "Amazon", "8.59", "File / log transfer"),
        ("Adafruit PCB coaster", "1", "Adafruit", "0.00", "Freebie, not used"),
    ]),
]
BOM_TOTAL = "$1,152.66"
BOM_COUNT = 21

# Bought, but stays with Jordan. The OAK-D still needs a USB 3 cable: a USB 2
# one throttles the depth stream.
KEPT_BACK = [
    ("USB-C to USB-A 3.1 Gen 2 cable (3 ft)", "1", "Amazon", "5.99",
     "OAK-D link"),
]
