@echo off
cd /d "%~dp0"
if not exist .toolchain\Scripts\python.exe (
  echo First run: installing the C++ compiler into .toolchain ^(about 100 MB^)
  py -3 -m venv .toolchain || goto :fail
)
.toolchain\Scripts\python.exe -c "import ziglang" 2>nul || .toolchain\Scripts\python.exe -m pip install --disable-pip-version-check ziglang==0.17.1 || goto :fail
.toolchain\Scripts\python.exe run.py %*
if errorlevel 1 goto :fail
exit /b 0
:fail
pause
