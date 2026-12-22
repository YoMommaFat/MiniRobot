@echo off
rem Upload the last compiled MiniRobot firmware via esp-link, retrying until avrdude succeeds.
rem Compile first in the Arduino IDE (Sketch - Verify/Compile).
set AVRDUDE=D:\GitHub\Arduino15\packages\MegaCore\tools\avrdude\8.0-arduino.1\bin\avrdude.exe
set CONF=D:\GitHub\Arduino15\packages\MegaCore\tools\avrdude\8.0-arduino.1\etc\avrdude.conf
set BUILD=D:\GitHub\arduino-build\sketches\F8FBD4D1DA3274B71B33423A77050BC3
set TRIES=10

for /L %%i in (1,1,%TRIES%) do (
  echo === Attempt %%i of %TRIES% ===
  "%AVRDUDE%" "-C%CONF%" -V -patmega2560 -curclock -Pnet:192.168.1.10:23 -b115200 -D -xstrict -xnometadata "-Ueeprom:w:%BUILD%\MiniRobot.ino.eep:i" "-Uflash:w:%BUILD%\MiniRobot.ino.hex:i"
  if not errorlevel 1 goto ok
)
echo Upload FAILED after %TRIES% attempts.
pause
exit /b 1

:ok
echo Upload OK.
pause
