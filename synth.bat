@echo off
REM ============================================================
REM synth.bat - synthesize frame_delivery with Yosys on Windows
REM and assert that no transparent latch is inferred.
REM Requires yosys on PATH.
REM ============================================================
setlocal
if not exist work mkdir work
yosys -s synth.ys
set RC=%errorlevel%
if %RC% neq 0 (
    echo SYNTHESIS / LATCH CHECK FAILED ^(exit %RC%^)
    exit /b %RC%
)
echo.
echo Synthesis OK. Netlist JSON: work\frame_delivery.json
endlocal
