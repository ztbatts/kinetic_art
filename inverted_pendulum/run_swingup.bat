@echo off
rem Double-click to watch the swing-up policy on the machine drawn in ..\cad.
rem Press U to start it. Add a number to hang link 2 that many mm off its middle:
rem   run_swingup.bat 0
call "%~dp0run_slider.bat" --built %*
