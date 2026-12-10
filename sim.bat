@echo off
REM ============================================================
REM sim.bat - compile and run the self-checking testbench on
REM Windows with Icarus Verilog (iverilog/vvp on PATH).
REM ============================================================
setlocal
if not exist work mkdir work

set RTL=rtl\frame_fifo.sv rtl\frame_arbiter.sv rtl\frame_delivery.sv
set TB=tb\tb_frame_delivery.sv

echo [1/2] Compiling with Icarus Verilog...
iverilog -g2012 -Wall -o work\sim.out -s tb_frame_delivery %RTL% %TB%
if errorlevel 1 (
    echo COMPILE FAILED
    exit /b 1
)

echo [2/2] Running simulation...
vvp work\sim.out
set RC=%errorlevel%
if %RC% neq 0 (
    echo SIMULATION REPORTED FAILURES ^(exit %RC%^)
    exit /b %RC%
)
echo.
echo Simulation finished. Waveform: wave.vcd
endlocal
