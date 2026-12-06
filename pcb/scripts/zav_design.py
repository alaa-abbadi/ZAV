"""ZAV carrier board v1: single source of truth for parts, pins, nets and placement.
Coordinates: robot frame in mm. X forward (right on screen), Y left (up on screen),
origin = board centre (directly above the wheel axle). Board is 100 x 80 mm.
Everything marked GUESS must be checked before ordering (see pcb/README.md)."""

FP = {
    "R": "Resistor_THT:R_Axial_DIN0204_L3.6mm_D1.6mm_P7.62mm_Horizontal",
    "C": "Capacitor_THT:C_Disc_D3.0mm_W1.6mm_P2.50mm",
    "CP8": "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm",
    "CP6": "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm",
    "CP10": "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm",
    "LED": "LED_THT:LED_D3.0mm",
    "BTN": "Button_Switch_THT:SW_PUSH_6mm",
    "XH2": "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
    "XH3": "Connector_JST:JST_XH_B3B-XH-A_1x03_P2.50mm_Vertical",
    "XH4": "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical",
    "TB2": "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
    "TB4": "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-4-5.08_1x04_P5.08mm_Horizontal",
    "H4": "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical",
    "H8": "Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical",
    "S8": "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical",
    "XT60": "Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal",
    "FUSE": "Fuse:Fuseholder_Blade_Mini_Keystone_3568",
    "TO220": "Package_TO_SOT_THT:TO-220-3_Vertical",
    "TO92": "Package_TO_SOT_THT:TO-92_Inline",
    "SSOP8": "Package_SO:SSOP-8_2.95x2.8mm_P0.65mm",
    "STEPSTICK": "Module:Pololu_Breakout-16_15.2x20.3mm",
    "ESP30": "zav:ESP32_DevKit_30pin_W25.4mm",
}

# (ref, value, footprint key, {pin: (name, net)}, (X, Y), rotation_deg, schematic group)
P = []
def add(ref, value, fp, pins, pos, rot=0, grp="misc"):
    P.append(dict(ref=ref, value=value, fp=FP[fp], pins=pins, pos=pos, rot=rot, grp=grp))

def two(a, b, na="1", nb="2"):
    return {"1": (na, a), "2": (nb, b)}

# ---------------- Power entry ----------------
add("J1", "XT60 battery in (3S LiPo)", "XT60", {"1": ("-", "GND"), "2": ("+", "VBAT_RAW")}, (41, 0), -90, "power")
add("F1", "15A mini blade fuse", "FUSE", two("VBAT_RAW", "VBAT_F"), (21.5, -3.5), 0, "power")
add("Q1", "IRF4905 P-FET reverse protection (GUESS)", "TO220",
    {"1": ("G", "Q1_G"), "2": ("D", "VBAT_F"), "3": ("S", "VBAT")}, (22, -12.6), 0, "power")
add("R1", "10k", "R", two("Q1_G", "GND"), (13.2, -13), 90, "power")
add("C1", "470uF 25V", "CP10", two("VBAT", "GND", "+", "-"), (24, 6.6), 0, "power")
add("J3", "7.4V buck module (off-board, >=10A)", "TB4",
    {"1": ("VIN+", "VBAT"), "2": ("VIN-", "GND"), "3": ("VOUT-", "GND"), "4": ("VOUT+", "+7V4")}, (-24, -34), 180, "power")
add("C2", "1000uF 16V", "CP10", two("+7V4", "GND", "+", "-"), (-22, -22), 0, "power")
add("J4", "5V buck module (off-board, 3A)", "H4",
    {"1": ("IN+", "VBAT"), "2": ("IN-", "GND"), "3": ("OUT-", "GND"), "4": ("OUT+", "+5V")}, (-46, -2), 180, "power")
add("C3", "100uF 16V", "CP8", two("+5V", "GND", "+", "-"), (-38, 1), 0, "power")
add("R2", "1k", "R", two("+5V", "LED_PWR"), (-26, 0), 0, "power")
add("D1", "Green LED (power)", "LED", two("GND", "LED_PWR", "K", "A"), (-26, 5), 0, "power")
# battery divider: 12.6V -> 2.27V at the ADC
add("R3", "100k", "R", two("VBAT", "VBAT_SENSE"), (6.3, -13), 0, "power")
add("R4", "22k", "R", two("VBAT_SENSE", "GND"), (6.3, -16.5), 0, "power")
add("C4", "100nF", "C", two("VBAT_SENSE", "GND"), (6.3, -20), 0, "power")

# ---------------- ESP32 (plain 30-pin DOIT DevKit V1, GUESS: check your board) ----------------
esp_left = ["EN", "VP_36", "VN_39", "IO34", "IO35", "IO32", "IO33", "IO25", "IO26", "IO27", "IO14", "IO12", "IO13", "GND", "VIN"]
esp_right = ["IO23", "IO22", "TX0", "RX0", "IO21", "IO19", "IO18", "IO5", "TX2_17", "RX2_16", "IO4", "IO2", "IO15", "GND", "3V3"]
esp_net = {"EN": None, "VP_36": "BTN1", "VN_39": "BTN2", "IO34": "VBAT_SENSE", "IO35": "KILL",
           "IO32": "IO32", "IO33": "DIR_R", "IO25": "STEP_R", "IO26": "STEP_L", "IO27": "DIR_L",
           "IO14": "IMU_INT", "IO12": "IO12", "IO13": "MOTOR_EN_CMD", "GND": "GND", "VIN": "+5V",
           "IO23": "LED_STAT_IO", "IO22": "SCL", "TX0": None, "RX0": None, "IO21": "SDA",
           "IO19": "TMC_UART", "IO18": "TMC_TX", "IO5": "IO5", "TX2_17": "SERVO_TX", "RX2_16": "SERVO_RX",
           "IO4": "SERVO_DIR", "IO2": None, "IO15": "IO15", "3V3": "+3V3"}
pins = {}
for i, n in enumerate(esp_left):
    pins[str(i + 1)] = (n, esp_net[n])
for i, n in enumerate(esp_right):
    pins[str(i + 16)] = (n, esp_net[n])
add("U1", "ESP32 DevKit 30-pin (socketed)", "ESP30", pins, (-18.5, 24), -90, "mcu")

# ---------------- IMU ----------------
add("J5", "GY-521 MPU6050 socket (centre, over axle)", "S8",
    {"1": ("VCC", "+5V"), "2": ("GND", "GND"), "3": ("SCL", "SCL"), "4": ("SDA", "SDA"),
     "5": ("XDA", None), "6": ("XCL", None), "7": ("AD0", "GND"), "8": ("INT", "IMU_INT")}, (0, 6.5), 90, "sensors")

# ---------------- Stepper drivers (TMC2209 StepStick modules) ----------------
def tmc(ref, pos, step, dirn, ms1, side):
    pins = {"1": ("EN", "MOTOR_EN_N"), "2": ("MS1", ms1), "3": ("MS2", "GND"),
            "4": ("PDN_UART", "TMC_UART"), "5": ("PDN_UART2", "TMC_UART"), "6": ("CLK", "GND"),
            "7": ("STEP", step), "8": ("DIR", dirn),
            "16": ("VM", "VBAT"), "15": ("GND", "GND"), "14": ("2B", f"M{side}_2B"), "13": ("2A", f"M{side}_2A"),
            "12": ("1A", f"M{side}_1A"), "11": ("1B", f"M{side}_1B"), "10": ("VIO", "+3V3"), "9": ("GND", "GND")}
    add(ref, f"TMC2209 module ({'left' if side=='L' else 'right'} wheel)", "STEPSTICK", pins, pos, 90, "drive")
tmc("U2", (30, 24), "STEP_L", "DIR_L", "GND", "L")        # UART address 0
tmc("U3", (30, -24), "STEP_R", "DIR_R", "+3V3", "R")      # UART address 1
for ref, side, y in (("J6", "L", 24), ("J7", "R", -24)):
    add(ref, f"{'Left' if side=='L' else 'Right'} NEMA17", "XH4",
        {"1": ("2B", f"M{side}_2B"), "2": ("2A", f"M{side}_2A"), "3": ("1A", f"M{side}_1A"), "4": ("1B", f"M{side}_1B")},
        (46, y), 90, "drive")
add("C5", "100uF 35V", "CP6", two("VBAT", "GND", "+", "-"), (35, 12.2), 0, "drive")
add("C6", "100uF 35V", "CP6", two("VBAT", "GND", "+", "-"), (35, -12.2), 0, "drive")
add("C7", "100nF", "C", two("+3V3", "GND"), (17.5, -24), 90, "drive")
add("R5", "1k", "R", two("TMC_TX", "TMC_UART"), (14, -24), 90, "drive")

# ---------------- Motor enable + kill switch (fail-safe: open switch = motors off) ----------------
add("R6", "10k", "R", two("+3V3", "MOTOR_EN_N"), (-5, -13), 0, "safety")
add("Q2", "BS170 N-FET", "TO92", {"1": ("D", "MOTOR_EN_N"), "2": ("G", "Q2_G"), "3": ("S", "KILL")}, (-14, -14), 0, "safety")
add("R7", "100R", "R", two("MOTOR_EN_CMD", "Q2_G"), (-5, -16.5), 0, "safety")
add("R8", "100k", "R", two("Q2_G", "GND"), (-24, -11.5), 0, "safety")
add("R9", "10k", "R", two("+3V3", "KILL"), (-24, -8), 0, "safety")
add("J8", "Kill switch (NC e-stop, off-board)", "XH2", two("KILL", "GND"), (-46, -12), 90, "safety")

# ---------------- Servo bus (half duplex, 1 Mbps) ----------------
add("U4", "74LVC2G241 (SN74LVC2G241DCT)", "SSOP8",
    {"1": ("1OE_N", "SERVO_DIR"), "2": ("1A", "SERVO_BUS"), "3": ("2Y", "SERVO_TXB"), "4": ("GND", "GND"),
     "5": ("2A", "SERVO_TX"), "6": ("1Y", "SERVO_RX"), "7": ("2OE", "SERVO_DIR"), "8": ("VCC", "+3V3")}, (2, -27), 0, "servo")
add("C8", "100nF", "C", two("+3V3", "GND"), (8, -28.5), 0, "servo")
add("R10", "100R", "R", two("SERVO_TXB", "SERVO_BUS"), (-5, -20), 0, "servo")
add("R11", "10k", "R", two("+3V3", "SERVO_BUS"), (-5, -23.5), 0, "servo")
add("R12", "10k", "R", two("+3V3", "SERVO_RX"), (6.3, -23.5), 0, "servo")
add("J9", "Servo bus A (J1-J3)", "XH3", {"1": ("GND", "GND"), "2": ("V+", "+7V4"), "3": ("DATA", "SERVO_BUS")}, (5.5, -36), 0, "servo")
add("J10", "Servo bus B (J4-J6 + gripper)", "XH3", {"1": ("GND", "GND"), "2": ("V+", "+7V4"), "3": ("DATA", "SERVO_BUS")}, (-6, -36), 0, "servo")

# ---------------- UI ----------------
add("SW1", "Button 1", "BTN", {"1": ("A", "BTN1"), "2": ("A2", "BTN1"), "3": ("B", "GND"), "4": ("B2", "GND")}, (-44, -24.5), 0, "ui")
add("SW2", "Button 2", "BTN", {"1": ("A", "BTN2"), "2": ("A2", "BTN2"), "3": ("B", "GND"), "4": ("B2", "GND")}, (-34, -24.5), 0, "ui")
add("R13", "10k", "R", two("+3V3", "BTN1"), (-36, -8), 0, "ui")
add("R14", "10k", "R", two("+3V3", "BTN2"), (-36, -11.5), 0, "ui")
add("R15", "330R", "R", two("LED_STAT_IO", "LED_STAT"), (-14, 0), 0, "ui")
add("D2", "Blue LED (status)", "LED", two("GND", "LED_STAT", "K", "A"), (-16, 5), 0, "ui")

# ---------------- Expansion ----------------
add("J11", "I2C spare (VL53L0X)", "H4", {"1": ("3V3", "+3V3"), "2": ("GND", "GND"), "3": ("SCL", "SCL"), "4": ("SDA", "SDA")}, (-36, -17.5), 90, "exp")
add("J12", "AUX / spare UART", "H8",
    {"1": ("5V", "+5V"), "2": ("3V3", "+3V3"), "3": ("GND", "GND"), "4": ("IO32", "IO32"),
     "5": ("IO5", "IO5"), "6": ("IO15", "IO15"), "7": ("IO12 (low at boot!)", "IO12"), "8": ("GND", "GND")}, (15, 29), 0, "exp")

POWER_NETS = ["VBAT_RAW", "VBAT_F", "VBAT_SW", "VBAT", "+7V4", "MA_1A", "ML_1A"]
HIGH_CURRENT = {"VBAT_RAW": 2.5, "VBAT_F": 2.5, "VBAT": 1.5, "+7V4": 2.5, "GND": 1.0, "+5V": 0.8,
                "ML_1A": 0.8, "ML_1B": 0.8, "ML_2A": 0.8, "ML_2B": 0.8, "MR_1A": 0.8, "MR_1B": 0.8, "MR_2A": 0.8, "MR_2B": 0.8}
HOLES = [(42, 36), (-42, 36), (42, -36), (-42, -36)]
BOARD = (100, 80)
