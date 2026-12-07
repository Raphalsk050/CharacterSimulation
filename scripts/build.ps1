# Builds the project out of tree (the source folder lives in OneDrive; build output must not).
# Usage: scripts\build.ps1 [-Config RelWithDebInfo] [-Target loco_lab,loco_tests]
param(
    [string]$Config = "RelWithDebInfo",
    [string[]]$Target = @("loco_lab", "loco_tests"),
    [string]$BuildDir = "C:\dev\_build\gta-loco",
    # MSVC toolset, e.g. 14.44. Empty: the newest 14.44 or later installed with Visual Studio 2022.
    [string]$Toolset = ""
)
$src = Split-Path -Parent $PSScriptRoot
New-Item -ItemType Directory -Force $BuildDir | Out-Null
# The Vulkan SDK's glslang needs MSVC 14.44's STL (the engine builds GL only below it), and Visual
# Studio may default to an older toolset. A folder configured with another toolset is configured
# again from scratch: one full rebuild.
if (-not $Toolset) {
    $vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -version "[17.0,18.0)" -property installationPath 2>$null | Select-Object -First 1
    $msvc = if ($vs) { Get-ChildItem "$vs\VC\Tools\MSVC" -Directory -ErrorAction SilentlyContinue |
        Where-Object { [version]$_.Name -ge [version]"14.44" } | Sort-Object { [version]$_.Name } | Select-Object -Last 1 }
    if ($msvc) { $Toolset = ($msvc.Name -split '\.')[0..1] -join '.' }
}
$cache = "$BuildDir\CMakeCache.txt"
if ($Toolset -and (Test-Path $cache) -and -not (Select-String -Path $cache -SimpleMatch "CMAKE_GENERATOR_TOOLSET:INTERNAL=v143,version=$Toolset" -Quiet)) {
    "MSVC toolset changes to ${Toolset}: configuring $BuildDir again (one full rebuild)"
    Remove-Item $cache, "$BuildDir\CMakeFiles" -Recurse -Force
}
# Always re-run the configure step: it is quick and it picks up new source files.
$tool = if ($Toolset) { @("-T", "v143,version=$Toolset") } else { @() }
cmake -S $src -B $BuildDir -G "Visual Studio 17 2022" @tool "-DCMAKE_POLICY_VERSION_MINIMUM=3.5" 2>&1 | Out-File -Encoding utf8 "$BuildDir\configure.log"
if ($LASTEXITCODE -ne 0) { Get-Content "$BuildDir\configure.log" -Tail 30; "CONFIGURE FAILED"; exit 1 }
$log = "$BuildDir\build.log"
cmake --build $BuildDir --config $Config --target $Target --parallel 2>&1 | Out-File -Encoding utf8 $log
$code = $LASTEXITCODE
# Print only what matters: errors.
Select-String -Path $log -Pattern ' error |fatal error|LNK\d+:' | Where-Object { $_.Line -notmatch 'LNK4098|LNK4099' } | Select-Object -First 40 | ForEach-Object { $_.Line.Trim() }
if ($code -ne 0) { "BUILD FAILED ($code). Full log: $log"; exit $code }
"BUILD OK ($Config)"
