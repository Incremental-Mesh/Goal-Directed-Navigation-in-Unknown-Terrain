@echo off
setlocal
cd /d "%~dp0"
where cl >nul 2>nul
if errorlevel 1 (
  for /f "usebackq tokens=*" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do call "%%i\Common7\Tools\VsDevCmd.bat" -arch=x64 >nul
)
if not exist build mkdir build
pushd build
cl /nologo /EHsc /std:c++17 /O2 /I"..\..\..\include" "..\runner.cpp" "..\..\..\src\dstar_extra_lite.cpp" "..\..\..\src\heap.cpp" "..\..\..\src\incremental.cpp" "..\..\..\src\mesh_astar.cpp" "..\..\..\src\mesh_dstar.cpp" "..\..\..\src\mesh_graph.cpp" "..\..\..\src\mpaa.cpp" "..\..\..\src\search_params.cpp" "..\..\..\src\searching.cpp" "..\..\..\src\structs.cpp" /Fe:runner.exe
exit /b %errorlevel%
