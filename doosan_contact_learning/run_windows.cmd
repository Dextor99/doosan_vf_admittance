@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "PYTHONUTF8=1"
set "PYTHONPATH="
set "PYTHONHOME="
set "MPLCONFIGDIR=%CD%\.tmp\mpl-win"
set "OPENBLAS_NUM_THREADS=1"
set "PY=.venv-win\Scripts\python.exe"
if not exist "%PY%" (
  echo Missing .venv-win. See docs/operation_manual.md.
  popd
  exit /b 1
)
if "%~1"=="" (
  "%PY%" -m assembly_lab
) else (
  "%PY%" -m %*
)
set "RESULT=%ERRORLEVEL%"
popd
exit /b %RESULT%
