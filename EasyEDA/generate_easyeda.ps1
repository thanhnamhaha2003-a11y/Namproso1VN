# PowerShell script sinh 3 file EasyEDA JSON
# Chạy: .\generate_easyeda.ps1

$OutputDir = "F:\Du an Drone ban hat giong\EasyEDA"
if (!(Test-Path $OutputDir)) { New-Item -ItemType Directory -Path $OutputDir -Force | Out-Null }

# ─────────────────────────────────────
# Counter for unique gge IDs
$global:ggeN = 1
function NextGge { $global:ggeN++; return "gge$($global:ggeN)" }
function ResetGge { $global:ggeN = 1 }

# ─────────────────────────────────────
# Pin generators
function LeftPin($bodyX, $y, $name, $etype=5, $len=30) {
    $tipX = $bodyX - $len
    $dotX = $bodyX
    $id = NextGge
    return "P~show~0~$etype~$tipX~$y~$name~$id~~0~0~$dotX~$y~~"
}
function RightPin($bodyRX, $y, $name, $etype=5, $len=30) {
    $tipX = $bodyRX + $len
    $dotX = $bodyRX
    $id = NextGge
    return "P~show~0~$etype~$tipX~$y~$name~$id~~180~0~$dotX~$y~~"
}
function Rect($x,$y,$w,$h,$color="#880000") {
    $id = NextGge
    return "R~$x~$y~0~0~$w~$h~$color~2~none~0~$id~0"
}
function Txt($x,$y,$s,$sz=11,$color="#000000") {
    $id = NextGge
    return "T~L~$x~$y~0~1~$color~$sz~~$s~$id~0"
}
function LblTxt($x,$y,$s) {
    $id = NextGge
    return "T~L~$x~$y~0~1~#0055AA~9~~$s~$id~0"
}

# ─────────────────────────────────────────────────────────────
# 1. PIXHAWK 4 MINI
# ─────────────────────────────────────────────────────────────
ResetGge
$shapes = [System.Collections.Generic.List[string]]::new()

$BX=350; $BRX=650; $BW=300; $BY=60; $SY=20

# Temporary arrays for left/right pins (added after rect)
$leftPins  = [System.Collections.Generic.List[string]]::new()
$rightPins = [System.Collections.Generic.List[string]]::new()

$ly = $BY + 50
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[POWER 6P JST-GH]") )
@(
 @("PWR_VCC1",4), @("PWR_VCC2",4), @("PWR_CURRENT",1),
 @("PWR_VOLTAGE",1), @("PWR_GND1",4), @("PWR_GND2",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$ly += 12
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[GPS MODULE 10P JST-GH]") )
@(
 @("GPS_VCC",4), @("GPS_TX_OUT",2), @("GPS_RX_IN",1), @("GPS_SCL1",3),
 @("GPS_SDA1",3), @("GPS_SAFETY_SW",1), @("GPS_SAFETY_LED",2),
 @("GPS_VDD_3V3",4), @("GPS_BUZZER",2), @("GPS_GND",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$ly += 12
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[TELEM1 6P JST-GH]") )
@(
 @("TELEM_VCC",4), @("TELEM_TX_OUT",2), @("TELEM_RX_IN",1),
 @("TELEM_CTS_IN",1), @("TELEM_RTS_OUT",2), @("TELEM_GND",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$ly += 12
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[RC IN 5P JST-GH]") )
@(
 @("RCIN_VDD5V_SBUS_RC",4), @("RCIN_SBUS",1), @("RCIN_RSSI",1),
 @("RCIN_VDD3V3_SPEKTRUM",4), @("RCIN_GND",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$ly += 12
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[CAN 4P JST-GH]") )
@(
 @("CAN_VCC",4), @("CAN_CANH",3), @("CAN_CANL",3), @("CAN_GND",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$ly += 12
$leftPins.Add( (LblTxt ($BX+5) ($ly-14) "[UART and I2C B 6P JST-GH]") )
@(
 @("I2CB_VCC",4), @("I2CB_TX_OUT",2), @("I2CB_RX_IN",1),
 @("I2CB_SCL2",3), @("I2CB_SDA2",3), @("I2CB_GND",4)
) | ForEach-Object { $leftPins.Add( (LeftPin $BX $ly $_[0] $_[1]) ); $ly += $SY }

$bodyBottomL = $ly + 20

# Right side
$ry = $BY + 50
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[MAIN OUT 8P PWM]") )
1..8 | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry "MAIN_FMU_CH$_" 2) ); $ry += $SY }

$ry += 12
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[CAP 4P JST-GH]") )
@(
 @("CAP_FMU_CAP1",1), @("CAP_FMU_CAP2",1), @("CAP_FMU_CAP3",1), @("CAP_TIM5_SPARE4",1)
) | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry $_[0] $_[1]) ); $ry += $SY }

$ry += 12
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[PPM 3P]") )
@(
 @("PPM_SIGNAL",1), @("PPM_VCC",4), @("PPM_GND",4)
) | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry $_[0] $_[1]) ); $ry += $SY }

$ry += 12
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[ADC IN 3P]") )
@(
 @("ADC_3V3_SPARE1",1), @("ADC_6V6_SPARE2",1), @("ADC_GND",4)
) | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry $_[0] $_[1]) ); $ry += $SY }

$ry += 12
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[FMU DEBUG 6P]") )
@(
 @("DBG_VT",2), @("DBG_TX",2), @("DBG_RX",1), @("DBG_SWDIO",3), @("DBG_SWCLK",2), @("DBG_GND",4)
) | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry $_[0] $_[1]) ); $ry += $SY }

$ry += 12
$rightPins.Add( (LblTxt ($BRX-190) ($ry-14) "[USB 4P]") )
@(
 @("USB_VBUS",4), @("USB_DM",3), @("USB_DP",3), @("USB_GND",4)
) | ForEach-Object { $rightPins.Add( (RightPin $BRX $ry $_[0] $_[1]) ); $ry += $SY }

$bodyBottom = [Math]::Max($bodyBottomL, $ry + 20)
$BH = $bodyBottom - $BY

# Build final shape list: rect first, then pins/labels
$shapes.Add( (Rect $BX $BY $BW $BH "#880000") )
$shapes.Add( (Txt ($BX+15) ($BY+14) "Pixhawk 4 Mini" 14 "#880000") )
$shapes.Add( (Txt ($BX+15) ($BY+30) "Holybro Flight Controller" 9 "#555555") )
$leftPins  | ForEach-Object { $shapes.Add($_) }
$rightPins | ForEach-Object { $shapes.Add($_) }

$px4doc = @{
    head   = @{ type=1; title="Pixhawk4_Mini"; description="Holybro Pixhawk 4 Mini Flight Controller - All connectors: POWER GPS TELEM1 RC_IN CAN UART_I2C_B MAIN_OUT CAP PPM ADC FMU_DEBUG USB"; docType="1"; schematic_version="1.1.0.0" }
    canvas = "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5"
    shape  = $shapes.ToArray()
    BBox   = @{ x=($BX-30); y=$BY; width=($BW+60); height=$BH }
}
$px4json = $px4doc | ConvertTo-Json -Depth 10 -Compress:$false
$px4json | Set-Content -Path "$OutputDir\Pixhawk4_Mini.json" -Encoding UTF8
Write-Host "OK Pixhawk4_Mini.json  pins=$( ($shapes | Where-Object {$_ -match '^P~'}).Count )"

# ─────────────────────────────────────────────────────────────
# 2. MATEK PDB-HEX
# ─────────────────────────────────────────────────────────────
ResetGge
$shapes2 = [System.Collections.Generic.List[string]]::new()
$lp2 = [System.Collections.Generic.List[string]]::new()
$rp2 = [System.Collections.Generic.List[string]]::new()

$BX2=300; $BRX2=700; $BW2=400; $BY2=60; $SY2=20

$ly2 = $BY2 + 50
$lp2.Add( (LblTxt ($BX2+5) ($ly2-14) "[BATTERY INPUT XT60]") )
@( @("BAT_PLUS",4), @("BAT_MINUS",4) ) | ForEach-Object { $lp2.Add( (LeftPin $BX2 $ly2 $_[0] $_[1]) ); $ly2 += $SY2 }

$ly2 += 12
$lp2.Add( (LblTxt ($BX2+5) ($ly2-14) "[MOTOR POWER PADS M1~M6]") )
1..6 | ForEach-Object {
    $lp2.Add( (LeftPin $BX2 $ly2 "M${_}_PLUS"  4) ); $ly2 += $SY2
    $lp2.Add( (LeftPin $BX2 $ly2 "M${_}_MINUS" 4) ); $ly2 += $SY2
}

$ly2 += 12
$lp2.Add( (LblTxt ($BX2+5) ($ly2-14) "[ESC SIGNAL BLHeli32 M1~M6]") )
1..6 | ForEach-Object { $lp2.Add( (LeftPin $BX2 $ly2 "M${_}_SIG" 1) ); $ly2 += $SY2 }

$ly2 += 12
$lp2.Add( (LblTxt ($BX2+5) ($ly2-14) "[ESC TELEMETRY TIM M1~M6]") )
1..6 | ForEach-Object { $lp2.Add( (LeftPin $BX2 $ly2 "M${_}_TIM" 2) ); $ly2 += $SY2 }

$bodyBottomL2 = $ly2 + 20

$ry2 = $BY2 + 50
$rp2.Add( (LblTxt ($BRX2-195) ($ry2-14) "[JST-SH-8P to FC]") )
@(
 @("JST_VX",2), @("JST_TIM",2), @("JST_RX4",1),
 @("JST_GND1",4), @("JST_CURR",2), @("JST_GND2",4), @("JST_VBAT",2)
) | ForEach-Object { $rp2.Add( (RightPin $BRX2 $ry2 $_[0] $_[1]) ); $ry2 += $SY2 }

$ry2 += 12
$rp2.Add( (LblTxt ($BRX2-195) ($ry2-14) "[REGULATED OUTPUTS]") )
@(
 @("OUT_5V_DEFAULT",2), @("OUT_9V",2), @("OUT_12V",2), @("OUT_VBAT",2)
) | ForEach-Object { $rp2.Add( (RightPin $BRX2 $ry2 $_[0] $_[1]) ); $ry2 += $SY2 }

$ry2 += 12
$rp2.Add( (LblTxt ($BRX2-195) ($ry2-14) "[VOLTAGE SELECT SOLDER PADS]") )
@( @("VSEL_5V",5), @("VSEL_9V",5), @("VSEL_12V",5) ) | ForEach-Object {
    $rp2.Add( (RightPin $BRX2 $ry2 $_[0] $_[1]) ); $ry2 += $SY2
}

$ry2 += 12
$rp2.Add( (LblTxt ($BRX2-195) ($ry2-14) "[COMMON GND]") )
$rp2.Add( (RightPin $BRX2 $ry2 "GND_MAIN" 4) ); $ry2 += $SY2

$bodyBottom2 = [Math]::Max($bodyBottomL2, $ry2 + 20)
$BH2 = $bodyBottom2 - $BY2

$shapes2.Add( (Rect $BX2 $BY2 $BW2 $BH2 "#224488") )
$shapes2.Add( (Txt ($BX2+15) ($BY2+14) "MATEK PDB-HEX 2~8S" 14 "#224488") )
$shapes2.Add( (Txt ($BX2+15) ($BY2+30) "Power Distribution Board - 6 Motor ESC Pads" 9 "#555555") )
$shapes2.Add( (Txt ($BX2+15) ($BY2+44) "BLHeli32 Signal+Telemetry | JST-SH-8P | 5V 9V 12V" 9 "#555555") )
$lp2 | ForEach-Object { $shapes2.Add($_) }
$rp2 | ForEach-Object { $shapes2.Add($_) }

$pdbdoc = @{
    head   = @{ type=1; title="MATEK_PDB_HEX_2_8S"; description="MATEKSYS PDB-HEX 2~8S. 6-motor pads BLHeli32. JST-SH-8P FC connector. 5V/9V/12V regulated outputs."; docType="1"; schematic_version="1.1.0.0" }
    canvas = "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5"
    shape  = $shapes2.ToArray()
    BBox   = @{ x=($BX2-30); y=$BY2; width=($BW2+60); height=$BH2 }
}
$pdbdoc | ConvertTo-Json -Depth 10 | Set-Content -Path "$OutputDir\MATEK_PDB_HEX_2_8S.json" -Encoding UTF8
Write-Host "OK MATEK_PDB_HEX_2_8S.json  pins=$( ($shapes2 | Where-Object {$_ -match '^P~'}).Count )"

# ─────────────────────────────────────────────────────────────
# 3. MATEK PM06D
# ─────────────────────────────────────────────────────────────
ResetGge
$shapes3 = [System.Collections.Generic.List[string]]::new()
$lp3 = [System.Collections.Generic.List[string]]::new()
$rp3 = [System.Collections.Generic.List[string]]::new()

$BX3=350; $BRX3=650; $BW3=300; $BY3=60; $SY3=20

$ly3 = $BY3 + 50
$lp3.Add( (LblTxt ($BX3+5) ($ly3-14) "[BAT INPUT Solder Pads]") )
@( @("BAT_PLUS",4), @("BAT_MINUS",4) ) | ForEach-Object { $lp3.Add( (LeftPin $BX3 $ly3 $_[0] $_[1]) ); $ly3 += $SY3 }

$ly3 += 12
$lp3.Add( (LblTxt ($BX3+5) ($ly3-14) "[OUTPUT Solder Pads]") )
@(
 @("B_PLUS_1",4), @("B_PLUS_2",4),
 @("GND_PAD_1",4), @("GND_PAD_2",4), @("GND_PAD_3",4)
) | ForEach-Object { $lp3.Add( (LeftPin $BX3 $ly3 $_[0] $_[1]) ); $ly3 += $SY3 }

$bodyBottomL3 = $ly3 + 20

$ry3 = $BY3 + 50
$rp3.Add( (LblTxt ($BRX3-175) ($ry3-14) "[JST-GH 6P to FC POWER]") )
@(
 @("FC_VCC1",4), @("FC_VCC2",4), @("FC_CURRENT",2),
 @("FC_VOLTAGE",2), @("FC_GND1",4), @("FC_GND2",4)
) | ForEach-Object { $rp3.Add( (RightPin $BRX3 $ry3 $_[0] $_[1]) ); $ry3 += $SY3 }

$ry3 += 12
$rp3.Add( (LblTxt ($BRX3-175) ($ry3-14) "[INTERNAL BEC]") )
@( @("BEC_5V3_3A",2) ) | ForEach-Object { $rp3.Add( (RightPin $BRX3 $ry3 $_[0] $_[1]) ); $ry3 += $SY3 }

$bodyBottom3 = [Math]::Max($bodyBottomL3, $ry3 + 20)
$BH3 = $bodyBottom3 - $BY3

$shapes3.Add( (Rect $BX3 $BY3 $BW3 $BH3 "#884400") )
$shapes3.Add( (Txt ($BX3+15) ($BY3+14) "MATEK PM06D" 14 "#884400") )
$shapes3.Add( (Txt ($BX3+15) ($BY3+30) "Power Module 2~6S | 5.3V/3A BEC" 9 "#555555") )
$shapes3.Add( (Txt ($BX3+15) ($BY3+44) "Current+Voltage Sensor | JST-GH 6P" 9 "#555555") )
$lp3 | ForEach-Object { $shapes3.Add($_) }
$rp3 | ForEach-Object { $shapes3.Add($_) }

$pm06doc = @{
    head   = @{ type=1; title="MATEK_PM06D"; description="MATEKSYS PM06D 2~6S Power Module. 5.3V/3A BEC. 0.25 ohm shunt current sense. JST-GH 6P to FC POWER port."; docType="1"; schematic_version="1.1.0.0" }
    canvas = "CA~1000~1000~#ffffff~yes~#cccccc~10~1000~1000~line~10~pixel~5"
    shape  = $shapes3.ToArray()
    BBox   = @{ x=($BX3-30); y=$BY3; width=($BW3+60); height=$BH3 }
}
$pm06doc | ConvertTo-Json -Depth 10 | Set-Content -Path "$OutputDir\MATEK_PM06D.json" -Encoding UTF8
Write-Host "OK MATEK_PM06D.json  pins=$( ($shapes3 | Where-Object {$_ -match '^P~'}).Count )"

Write-Host ""
Write-Host "=== DONE! 3 files saved to: $OutputDir ==="
Write-Host "Import vao EasyEDA: Library > Import from file > chon tung file .json"
