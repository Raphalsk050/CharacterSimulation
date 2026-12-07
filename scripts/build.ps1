# Builds the project out of tree (the source folder lives in OneDrive; build output must not).
# Usage: scripts\build.ps1 [-Config RelWithDebInfo] [-Target loco_lab,loco_tests]
param(
    [string]$Config = "RelWithDebInfo",
    [string[]]$Target = @("loco_lab", "loco_tests"),
    [string]$BuildDir = "C:\dev\_build\gta-loco",
    # MSVC toolset version for a new build folder, e.g. 14.44 (the Vulkan SDK's glslang needs 14.44's STL).
    [string]$Toolset = ""
)
$src = Split-Path -Parent $PSScriptRoot
New-Item -ItemType Directory -Force $BuildDir | Out-Null
# Always re-run the configure step: it is quick and it picks up new source files.
$tool = if ($Toolset) { @("-T", "v143,version=$Toolset") } else { @() }
cmake -S $src -B $BuildDir -G "Visual Studio 17 2022" @tool "-DCMAKE_POLICY_VERSION_MINIMUM=3.5" 2>&1 | Out-File -Encoding utf8 "$BuildDir\configure.log"
if ($LASTEXITCODE -ne 0) { Get-Content "$BuildDir\configure.log" -Tail 30; "CONFIGURE FAILED"; exit 1 }
$log = "$BuildDir\build.log"
cmake --build $BuildDir --config $Config --target $Target --parallel 2>&1 | Out-File -Encoding utf8 $log
$code = $LASTEXITCODE
# Print only what matters: errors.
Select-String -Path $log -Pattern ' error |fatal error|LNK\d+:' | Where-Object { $_.Line -notmatch 'LNK4098' } | Select-Object -First 40 | ForEach-Object { $_.Line.Trim() }
if ($code -ne 0) { "BUILD FAILED ($code). Full log: $log"; exit $code }
"BUILD OK ($Config)"
