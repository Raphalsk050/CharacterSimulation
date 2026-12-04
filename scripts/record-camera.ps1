# Play as usual while every frame is recorded, with what the graphics card was doing, to look
# into stutters. Move around the way that stutters, then close the game (Esc).
#   scripts\record-camera.ps1
param([string]$BuildDir = "C:\dev\_build\gta-loco", [string]$Config = "RelWithDebInfo")
$out = Join-Path $BuildDir "trace"
New-Item -ItemType Directory -Force $out | Out-Null
$env:LOCO_TRACE = Join-Path $out "frames.csv"
Remove-Item env:LOCO_SPIN -ErrorAction SilentlyContinue  # removed, not "": PowerShell 7.7 keeps an empty variable
$gpu = Start-Process nvidia-smi -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $out "gpu.csv") `
    -ArgumentList "--query-gpu=timestamp,utilization.gpu,utilization.encoder,clocks.gr,power.draw,temperature.gpu --format=csv -lms 250"
$procs = Start-Process nvidia-smi -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $out "gpu_procs.txt") `
    -ArgumentList "pmon -s u -o T -d 1"
try { & "$PSScriptRoot\run.ps1" -NoBuild -Config $Config -BuildDir $BuildDir }
finally {
    Stop-Process -Id $gpu.Id, $procs.Id -ErrorAction SilentlyContinue
    Remove-Item env:LOCO_TRACE -ErrorAction SilentlyContinue
}
"Registro salvo em $out"
