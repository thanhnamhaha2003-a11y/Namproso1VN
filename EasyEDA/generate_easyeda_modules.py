"""
EasyEDA Schematic Symbol Generator
Tạo 3 module EasyEDA Standard JSON:
  1. Holybro Pixhawk 4 Mini (Flight Controller)
  2. MATEK PDB-HEX 2~8S (Power Distribution Board)
  3. MATEK PM06D (Power Module)

Cách import vào EasyEDA Standard:
  Library > Import from file > chọn file .json
"""

import json, os

OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

# ─────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────
_gge_counter = [1]

def gge():
    _gge_counter[0] += 1
    return f"gge{_gge_counter[0]}"

def reset_gge():
    _gge_counter[0] = 1

# electricType: 0=undef, 1=input, 2=output, 3=bidir, 4=power, 5=passive
def left_pin(x_body, y, name, etype=5, pin_len=30):
    """Pin trên cạnh TRÁI body (kết nối dây từ bên trái)"""
    tip_x = x_body - pin_len      # điểm kết nối dây (ngoài body)
    dot_x = x_body                 # điểm chạm body
    # P~show~locked~etype~tipX~tipY~name~id~net~rot~inv~dotX~dotY~~
    return f"P~show~0~{etype}~{tip_x}~{y}~{name}~{gge()}~~0~0~{dot_x}~{y}~~"

def right_pin(x_body_right, y, name, etype=5, pin_len=30):
    """Pin trên cạnh PHẢI body"""
    tip_x = x_body_right + pin_len
    dot_x = x_body_right
    return f"P~show~0~{etype}~{tip_x}~{y}~{name}~{gge()}~~180~0~{dot_x}~{y}~~"

def rect(x, y, w, h, color="#880000", stroke=2):
    return f"R~{x}~{y}~0~0~{w}~{h}~{color}~{stroke}~none~0~{gge()}~0"

def text(x, y, txt, size=11, color="#000000"):
    return f"T~L~{x}~{y}~0~1~{color}~{size}~~{txt}~{gge()}~0"

def sep_line(x1, y1, x2, y2, color="#880080"):
    return f"L~{x1}~{y1}~{x2}~{y2}~{color}~1~0~none~gge{_gge_counter[0]+1}~0"

def label_text(x, y, txt, size=9, color="#0000CC"):
    return f"T~L~{x}~{y}~0~1~{color}~{size}~~{txt}~{gge()}~0"


# ─────────────────────────────────────────────────────────────
# 1. PIXHAWK 4 MINI
# ─────────────────────────────────────────────────────────────
def make_pixhawk4_mini():
    reset_gge()
    shapes = []

    BX = 350   # body left X
    BRX = 650  # body right X
    BW = 300   # body width
    BY = 60    # body top Y

    SY = 20    # vertical pin spacing

    # ── Left side pins ────────────────────────────────────────
    # POWER (6 pins) — electric type 4 = power
    ly = BY + 40
    shapes.append(label_text(BX+5, ly-12, "[POWER — 6P JST-GH]", 8, "#005500"))
    for name, et in [
        ("PWR_VCC1",     4),
        ("PWR_VCC2",     4),
        ("PWR_CURRENT",  1),
        ("PWR_VOLTAGE",  1),
        ("PWR_GND1",     4),
        ("PWR_GND2",     4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[GPS MODULE — 10P JST-GH]", 8, "#005500"))
    for name, et in [
        ("GPS_VCC",            4),
        ("GPS_TX_OUT",         2),
        ("GPS_RX_IN",          1),
        ("GPS_SCL1",           3),
        ("GPS_SDA1",           3),
        ("GPS_SAFETY_SW",      1),
        ("GPS_SAFETY_LED",     2),
        ("GPS_VDD_3V3",        4),
        ("GPS_BUZZER",         2),
        ("GPS_GND",            4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[TELEM1 — 6P JST-GH]", 8, "#005500"))
    for name, et in [
        ("TELEM_VCC",    4),
        ("TELEM_TX_OUT", 2),
        ("TELEM_RX_IN",  1),
        ("TELEM_CTS_IN", 1),
        ("TELEM_RTS_OUT",2),
        ("TELEM_GND",    4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[RC IN — 5P JST-GH]", 8, "#005500"))
    for name, et in [
        ("RCIN_VDD5V_SBUS_RC", 4),
        ("RCIN_SBUS",          1),
        ("RCIN_RSSI",          1),
        ("RCIN_VDD3V3_SPEKTRUM",4),
        ("RCIN_GND",           4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[CAN — 4P JST-GH]", 8, "#005500"))
    for name, et in [
        ("CAN_VCC",  4),
        ("CAN_CANH", 3),
        ("CAN_CANL", 3),
        ("CAN_GND",  4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[UART & I2C B — 6P JST-GH]", 8, "#005500"))
    for name, et in [
        ("I2CB_VCC",    4),
        ("I2CB_TX_OUT", 2),
        ("I2CB_RX_IN",  1),
        ("I2CB_SCL2",   3),
        ("I2CB_SDA2",   3),
        ("I2CB_GND",    4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    body_bottom = ly + 20

    # ── Right side pins ───────────────────────────────────────
    ry = BY + 40
    shapes.append(label_text(BRX - 155, ry-12, "[MAIN OUT — 8P PWM]", 8, "#005500"))
    for i in range(1, 9):
        shapes.append(right_pin(BRX, ry, f"MAIN_FMU_CH{i}", 2))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 155, ry-12, "[CAP — 4P JST-GH]", 8, "#005500"))
    for name, et in [
        ("CAP_FMU_CAP1",   1),
        ("CAP_FMU_CAP2",   1),
        ("CAP_FMU_CAP3",   1),
        ("CAP_TIM5_SPARE4",1),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 155, ry-12, "[PPM — 3P]", 8, "#005500"))
    for name, et in [
        ("PPM_SIGNAL", 1),
        ("PPM_VCC",    4),
        ("PPM_GND",    4),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 155, ry-12, "[ADC IN — 3P]", 8, "#005500"))
    for name, et in [
        ("ADC_3V3_SPARE1", 1),
        ("ADC_6V6_SPARE2", 1),
        ("ADC_GND",        4),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 155, ry-12, "[FMU DEBUG — 6P]", 8, "#005500"))
    for name, et in [
        ("DBG_VT",    2),
        ("DBG_TX",    2),
        ("DBG_RX",    1),
        ("DBG_SWDIO", 3),
        ("DBG_SWCLK", 2),
        ("DBG_GND",   4),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 155, ry-12, "[USB — 4P]", 8, "#005500"))
    for name, et in [
        ("USB_VBUS", 4),
        ("USB_DM",   3),
        ("USB_DP",   3),
        ("USB_GND",  4),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    body_bottom = max(body_bottom, ry + 20)
    BH = body_bottom - BY

    # ── Body rectangle & title ────────────────────────────────
    shapes.insert(0, rect(BX, BY, BW, BH))
    shapes.insert(1, text(BX + 15, BY + 12, "Pixhawk 4 Mini", 14, "#880000"))
    shapes.insert(2, text(BX + 15, BY + 28, "Holybro Flight Controller", 9, "#555555"))

    doc = {
        "head": {
            "type": 1,
            "title": "Pixhawk4_Mini",
            "description": "Holybro Pixhawk 4 Mini - Flight Controller. Connectors: POWER, GPS, TELEM1, RC_IN, CAN, UART_I2C_B, MAIN_OUT, CAP, PPM, ADC, FMU_DEBUG, USB",
            "docType": "1",
            "schematic_version": "1.1.0.0"
        },
        "canvas": "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5",
        "shape": shapes,
        "BBox": {"x": BX - 30, "y": BY, "width": BW + 60, "height": BH}
    }
    return doc


# ─────────────────────────────────────────────────────────────
# 2. MATEK PDB-HEX 2~8S
# ─────────────────────────────────────────────────────────────
def make_matek_pdb_hex():
    reset_gge()
    shapes = []

    BX  = 300
    BRX = 700
    BW  = 400
    BY  = 60
    SY  = 20

    # ── Left side ─────────────────────────────────────────────
    ly = BY + 40
    shapes.append(label_text(BX+5, ly-12, "[BATTERY INPUT — XT60]", 8, "#005500"))
    for name, et in [
        ("BAT_PLUS",    4),
        ("BAT_MINUS",   4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[MOTOR 1~6  POWER PADS]", 8, "#005500"))
    for i in range(1, 7):
        shapes.append(left_pin(BX, ly, f"M{i}_PLUS",  4))
        ly += SY
        shapes.append(left_pin(BX, ly, f"M{i}_MINUS", 4))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[MOTOR 1~6  SIGNAL (BLHeli32)]", 8, "#005500"))
    for i in range(1, 7):
        shapes.append(left_pin(BX, ly, f"M{i}_SIG", 1))
        ly += SY

    ly += 10
    shapes.append(label_text(BX+5, ly-12, "[MOTOR 1~6  TELEMETRY]", 8, "#005500"))
    for i in range(1, 7):
        shapes.append(left_pin(BX, ly, f"M{i}_TIM", 2))
        ly += SY

    body_bottom_l = ly + 20

    # ── Right side ────────────────────────────────────────────
    ry = BY + 40
    shapes.append(label_text(BRX - 185, ry-12, "[JST-SH-8P — FC CONNECTOR]", 8, "#005500"))
    for name, et in [
        ("JST_VX",    2),
        ("JST_TIM",   2),
        ("JST_RX4",   1),
        ("JST_GND1",  4),
        ("JST_CURR",  2),
        ("JST_GND2",  4),
        ("JST_VBAT",  2),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 185, ry-12, "[REGULATED OUTPUTS]", 8, "#005500"))
    for name, et in [
        ("OUT_5V_DEFAULT", 2),
        ("OUT_9V",         2),
        ("OUT_12V",        2),
        ("OUT_VBAT",       2),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 185, ry-12, "[VOLTAGE SELECT PADS]", 8, "#005500"))
    for name, et in [
        ("VSEL_5V",  5),
        ("VSEL_9V",  5),
        ("VSEL_12V", 5),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 10
    shapes.append(label_text(BRX - 185, ry-12, "[GND PADS]", 8, "#005500"))
    shapes.append(right_pin(BRX, ry, "GND_PAD", 4))
    ry += SY

    body_bottom = max(body_bottom_l, ry + 20)
    BH = body_bottom - BY

    shapes.insert(0, rect(BX, BY, BW, BH, "#2244AA"))
    shapes.insert(1, text(BX + 15, BY + 12, "MATEK PDB-HEX", 14, "#2244AA"))
    shapes.insert(2, text(BX + 15, BY + 28, "MATEKSYS 2~8S Power Distribution Board", 9, "#555555"))
    shapes.insert(3, text(BX + 15, BY + 42, "BLHeli32 6xESC Telemetry | JST-SH-8P to FC", 9, "#555555"))

    doc = {
        "head": {
            "type": 1,
            "title": "MATEK_PDB_HEX_2_8S",
            "description": "MATEKSYS PDB-HEX 2~8S Power Distribution Board. 6-motor ESC pads with BLHeli32 signal & telemetry. JST-SH-8P FC connector. Regulated 5V/9V/12V/Vbat outputs.",
            "docType": "1",
            "schematic_version": "1.1.0.0"
        },
        "canvas": "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5",
        "shape": shapes,
        "BBox": {"x": BX - 30, "y": BY, "width": BW + 60, "height": BH}
    }
    return doc


# ─────────────────────────────────────────────────────────────
# 3. MATEK PM06D Power Module
# ─────────────────────────────────────────────────────────────
def make_matek_pm06d():
    reset_gge()
    shapes = []

    BX  = 350
    BRX = 650
    BW  = 300
    BY  = 60
    SY  = 20

    # ── Left side ─────────────────────────────────────────────
    ly = BY + 40
    shapes.append(label_text(BX+5, ly-12, "[BATTERY INPUT — Solder Pad]", 8, "#005500"))
    for name, et in [
        ("BAT_PLUS",  4),
        ("BAT_MINUS", 4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    ly += 15
    shapes.append(label_text(BX+5, ly-12, "[BATTERY OUTPUT — Solder Pad]", 8, "#005500"))
    for name, et in [
        ("B_PLUS_1",  4),
        ("B_PLUS_2",  4),
        ("GND_PAD_1", 4),
        ("GND_PAD_2", 4),
        ("GND_PAD_3", 4),
    ]:
        shapes.append(left_pin(BX, ly, name, et))
        ly += SY

    body_bottom_l = ly + 20

    # ── Right side — JST 6-pin to FC POWER ────────────────────
    ry = BY + 40
    shapes.append(label_text(BRX - 165, ry-12, "[JST-GH 6P → FC POWER PORT]", 8, "#005500"))
    for name, et in [
        ("FC_VCC1",     4),
        ("FC_VCC2",     4),
        ("FC_CURRENT",  2),   # current sense output
        ("FC_VOLTAGE",  2),   # voltage sense output
        ("FC_GND1",     4),
        ("FC_GND2",     4),
    ]:
        shapes.append(right_pin(BRX, ry, name, et))
        ry += SY

    ry += 15
    shapes.append(label_text(BRX - 165, ry-12, "[INTERNAL SPECS]", 8, "#005500"))
    # Info-only passive pins (no physical connection needed)
    for name in [
        ("VOUT_5V3_3A",  2),
        ("SHUNT_0R25",   5),
        ("CURR_SENSE",   2),
    ]:
        shapes.append(right_pin(BRX, ry, name[0], name[1]))
        ry += SY

    body_bottom = max(body_bottom_l, ry + 20)
    BH = body_bottom - BY

    shapes.insert(0, rect(BX, BY, BW, BH, "#884400"))
    shapes.insert(1, text(BX + 15, BY + 12, "MATEK PM06D", 14, "#884400"))
    shapes.insert(2, text(BX + 15, BY + 28, "MATEKSYS Power Module | 2~6S", 9, "#555555"))
    shapes.insert(3, text(BX + 15, BY + 42, "5.3V/3A BEC | Current & Voltage Sensor", 9, "#555555"))

    doc = {
        "head": {
            "type": 1,
            "title": "MATEK_PM06D",
            "description": "MATEKSYS PM06D Power Module. 2~6S LiPo input. 5.3V/3A BEC output. Current (0.25 ohm shunt) and voltage sensing. JST-GH 6P connector to FC POWER port.",
            "docType": "1",
            "schematic_version": "1.1.0.0"
        },
        "canvas": "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5",
        "shape": shapes,
        "BBox": {"x": BX - 30, "y": BY, "width": BW + 60, "height": BH}
    }
    return doc


# ─────────────────────────────────────────────────────────────
# MAIN — Write all 3 JSON files
# ─────────────────────────────────────────────────────────────
if __name__ == "__main__":
    components = [
        ("Pixhawk4_Mini.json",      make_pixhawk4_mini()),
        ("MATEK_PDB_HEX_2_8S.json", make_matek_pdb_hex()),
        ("MATEK_PM06D.json",         make_matek_pm06d()),
    ]

    for filename, doc in components:
        path = os.path.join(OUTPUT_DIR, filename)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f, ensure_ascii=False, indent=2)
        print(f"✅ Saved: {path}")
        pin_count = sum(1 for s in doc["shape"] if isinstance(s, str) and s.startswith("P~"))
        print(f"   Pins: {pin_count}")

    print("\n🎉 Done! Import vào EasyEDA:")
    print("   Library > Import from file > chọn từng file .json")
