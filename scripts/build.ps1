$ErrorActionPreference = 'Stop'
$workspace = Split-Path -Parent $PSScriptRoot
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
$installation = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $installation) { throw 'MSVC Build Tools installation not found' }
$compilerTools = Join-Path $installation 'VC/Tools/MSVC/14.42.34433/bin/Hostx64/x64'
if (!(Test-Path -LiteralPath (Join-Path $compilerTools 'cl.exe'))) { throw 'MSVC v143 14.42 x64 tools not found' }
$env:PATH = "$compilerTools;$env:PATH"
$buildTemp = Join-Path $workspace 'x64/Temp'
New-Item -ItemType Directory -Path $buildTemp -Force | Out-Null
$env:TEMP = $buildTemp
$env:TMP = $buildTemp
& (Join-Path $installation 'MSBuild/Current/Bin/MSBuild.exe') (Join-Path $workspace 'LBM_MRLBM.vcxproj') /m /t:Build /p:Configuration=Release /p:Platform=x64 /p:PreferredToolArchitecture=x64 /v:minimal /nologo
if ($LASTEXITCODE -ne 0) { throw "LBM build failed ($LASTEXITCODE)" }
