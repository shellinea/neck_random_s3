@echo off
setlocal
where cl >nul 2>&1 || (echo Open x64 Native Tools Command Prompt first. & exit /b 2)
set "LAB=%~dp0.."
if not exist "%LAB%\build\host" mkdir "%LAB%\build\host"
pushd "%LAB%\build\host" || exit /b 2
set "FLAGS=/nologo /std:c++17 /EHsc /W4"
set "SRC=%LAB%\main"
set "STEPS=%LAB%\steps"
call :run 00_first_pose || goto failed
call :run 01_geometry "%SRC%\geometry.cpp" || goto failed
call :run 02_objects "%SRC%\geometry.cpp" "%SRC%\input.cpp" || goto failed
call :run 03_motion "%SRC%\geometry.cpp" "%SRC%\input.cpp" "%SRC%\motion.cpp" || goto failed
call :run 04_polymorphism "%SRC%\geometry.cpp" "%SRC%\input.cpp" "%SRC%\motion.cpp" || goto failed
call :run 06_threads || goto failed
echo All six workstation stages passed. Stage 05 uses ESP-IDF.
popd
exit /b 0

:run
cl %FLAGS% /I"%SRC%" "%STEPS%\%1.cpp" %2 %3 %4 /Fe:%1.exe || exit /b 1
%1.exe
exit /b %errorlevel%

:failed
popd
exit /b 1
