param([string]$ProbeSource = "$PSScriptRoot/check_lbm_physics.cpp")
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$source = Get-Item -LiteralPath $ProbeSource
$build = New-Item -ItemType Directory -Force -Path (Join-Path $root "x64/Temp/physics-regression/$($source.BaseName)")
$env:TEMP = $build.FullName
$env:TMP = $build.FullName
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
Import-Module (Join-Path $vs 'Common7/Tools/Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64 -vcvars_ver=14.42' | Out-Null
$cuda = 'C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v13.3'
$objects = Get-ChildItem "$root/LBM_MRLBM/x64/Release" -Filter '*.obj' | Where-Object Name -ne 'testMrLBM2D.obj' | ForEach-Object FullName
$exe = Join-Path $build.FullName 'check.exe'
& cl /nologo /EHsc /std:c++17 /O2 /MD /utf-8 "/I$root/src" "/I$root/3rdParty" "/I$root/3rdParty/imgui" "/I$cuda/include" $source.FullName "/Fo$build/check.obj" "/Fe$exe" $objects /link /LTCG "/LIBPATH:$cuda/lib/x64" cudart.lib cudadevrt.lib user32.lib gdi32.lib shell32.lib advapi32.lib
if ($LASTEXITCODE) { throw "Regression driver build failed ($LASTEXITCODE)" }
& $exe
if ($LASTEXITCODE) { throw "Regression failed ($LASTEXITCODE)" }
