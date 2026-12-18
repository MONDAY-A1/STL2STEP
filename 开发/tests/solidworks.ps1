param([string]$Folder=(Join-Path $PSScriptRoot '..\..\验证结果\1.9.2\警告与超差测试'))
$ErrorActionPreference='Stop'
if(-not (Get-ChildItem -LiteralPath $Folder -File -Filter '*.step')){ throw 'No STEP files' }
$dll='C:\Program Files\SW2024\SOLIDWORKS\api\redist\SolidWorks.Interop.sldworks.dll'
$build=Join-Path $PSScriptRoot '..\build'
New-Item -Path $build -ItemType Directory -Force | Out-Null
Copy-Item -LiteralPath $dll -Destination $build
& "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:exe "/out:$build\Verify.exe" "/reference:$dll" "$PSScriptRoot\ImportCheck.cs"
if($LASTEXITCODE -ne 0){ throw 'Failed to compile SolidWorks check' }
& "$build\Verify.exe" (Resolve-Path -LiteralPath $Folder).Path
if($LASTEXITCODE -ne 0){ throw 'SolidWorks import failed' }
