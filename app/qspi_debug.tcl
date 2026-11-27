# Step-by-step QSPI bring-up debug for stm32h750vb_bldc
# Usage (power-cycle the board first!):
#   openocd -f boards/vendor/stm32h750vb_bldc/support/openocd.cfg -f qspi_debug.tcl
 
# Override the reset-init handler from openocd.cfg: no qspi_init, no probe, stay at 1.8 MHz
$_CHIPNAME.cpu0 configure -event reset-init { adapter speed 1800 }
 
proc show {name addr} {
    echo [format "  %-10s @0x%08x = 0x%08x" $name $addr [mrw $addr]]
}
 
init
reset init
 
echo "=== 0: baseline reads ==="
show AHB4ENR  0x580244E0
show AHB3ENR  0x580244D4
show D1CCIPR  0x5802444C
 
echo "=== 1: RCC clocks ==="
mmw 0x580244E0 0x0000001A 0
mmw 0x5802444C 0 0x00000030
mmw 0x580244D4 0x00004000 0
show AHB4ENR  0x580244E0
show AHB3ENR  0x580244D4
show D1CCIPR  0x5802444C
 
echo "=== 2: QSPI reset pulse ==="
mmw 0x5802447C 0x00004000 0
mmw 0x5802447C 0 0x00004000
show AHB3RSTR 0x5802447C
 
echo "=== 3: QSPI registers readable? ==="
show QSPI_CR  0x52005000
show QSPI_DCR 0x52005004
show QSPI_SR  0x52005008
 
echo "=== 4: GPIOB (PB2, PB10) ==="
mmw 0x58020400 0x00200020 0x00300030
mmw 0x58020408 0x00300030 0
mmw 0x5802040C 0x00100000 0x00300030
mmw 0x58020420 0x00000900 0x00000F00
mmw 0x58020424 0x00000900 0x00000F00
show B_MODER  0x58020400
show B_AFRL   0x58020420
show B_AFRH   0x58020424
 
echo "=== 5: GPIOD (PD11, PD12, PD13) ==="
mmw 0x58020C00 0x0A800000 0x0FC00000
mmw 0x58020C08 0x0FC00000 0
mmw 0x58020C0C 0x04000000 0x0FC00000
mmw 0x58020C24 0x00999000 0x00FFF000
show D_MODER  0x58020C00
show D_AFRH   0x58020C24
 
echo "=== 6: GPIOE (PE2) ==="
mmw 0x58021000 0x00000020 0x00000030
mmw 0x58021008 0x00000030 0
mmw 0x5802100C 0x00000010 0x00000030
mmw 0x58021020 0x00000900 0x00000F00
show E_MODER  0x58021000
show E_AFRL   0x58021020
 
echo "=== 7: QSPI CR / DCR / enable ==="
mww 0x52005000 0x02400018
mww 0x52005004 0x00170200
mmw 0x52005000 0x00000001 0
show QSPI_CR  0x52005000
show QSPI_DCR 0x52005004
show QSPI_SR  0x52005008
 
echo "=== 8: manual JEDEC ID (0x9F), indirect read, 1-line, 3 bytes ==="
mww 0x5200500C 0x0000001B            ;# FCR: clear flags
mww 0x52005010 0x00000002            ;# DLR: 3 bytes
mww 0x52005014 0x0500019F            ;# CCR: FMODE=01, DMODE=01, IMODE=01, INSTR=0x9F (starts transfer)
sleep 10
set sr [mrw 0x52005008]
echo [format "  SR after cmd = 0x%08x  (TCF=%d BUSY=%d FLEVEL=%d)" \
    $sr [expr {($sr >> 1) & 1}] [expr {($sr >> 5) & 1}] [expr {($sr >> 8) & 0x3F}]]
 
if {(($sr >> 8) & 0x3F) > 0} {
    echo [format "  DR = 0x%08x  (expect 0x..1840ef for W25Q128JV)" [mrw 0x52005020]]
} else {
    echo "  FIFO empty: NOT reading DR (that would stall the bus)"
    echo "  -> transfer did not complete; aborting QSPI"
    mmw 0x52005000 0x00000002 0      ;# CR: ABORT
}
show QSPI_SR  0x52005008
 
echo "=== done ==="
shutdown
 
