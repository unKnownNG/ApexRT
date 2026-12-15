@echo off
setlocal
set TARGET_IP=192.168.56.101
set TARGET_USER=root
set TARGET_PORT=22
set REMOTE_DIR=/tmp/qcrit3
set BIN=build\x86_64-debug\qcrit4

if not exist "%BIN%" (
  echo [ERROR] %BIN% not found. Build first.
  exit /b 1
)
ssh -p %TARGET_PORT% %TARGET_USER%@%TARGET_IP% mkdir -p %REMOTE_DIR%
if errorlevel 1 (
  echo [ERROR] ssh failed. Check IP, sshd on the guest, VM network mode.
  exit /b 1
)
scp -P %TARGET_PORT% "%BIN%" %TARGET_USER%@%TARGET_IP%:%REMOTE_DIR%/qcrit4
if errorlevel 1 (
  echo [ERROR] scp failed.
  exit /b 1
)
ssh -p %TARGET_PORT% %TARGET_USER%@%TARGET_IP% chmod +x %REMOTE_DIR%/qcrit4
echo [OK] Deployed to %REMOTE_DIR%. On the guest: cd %REMOTE_DIR% then ./qcrit4 --scenario f1 --arm governor
endlocal
