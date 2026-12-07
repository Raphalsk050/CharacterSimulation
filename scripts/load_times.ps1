# Times the loading of each level: from the program's start to its exit, one second after it is
# ready (LOCO_QUIT_AT=1), with the "## load:" and "## start:" lines it prints on the way.
#   scripts\load_times.ps1                              every level, warm (the caches as they are)
#   scripts\load_times.ps1 -Levels forest -Cold         the forest with no cache at all
#   scripts\load_times.ps1 -Levels forest -Runs 2       two runs each (A/B: timings swing)
#   scripts\load_times.ps1 -Budget                      fail if a level is over its budget (warm)
#   scripts\load_times.ps1 -Levels test,forest -CacheCheck
#       the engine's cache of worked-out data (DiskCache), per level: the digest of what it gave out
#       must be the one of a run without it (SE_CACHE=0), with its folder gone, warm, and with every
#       file of it spoiled (each then rejected and worked out again)
# A level's name "test" is the test level (no LOCO_LEVEL).
param(
    [string[]]$Levels = @("test", "forest", "islands", "water", "police", "city"),
    [switch]$Cold,             # empty the run folder's caches first (cache\ and the engine's)
    [int]$Runs = 1,
    [switch]$Budget,           # compare each warm run with $Budgets below; exit 1 if over
    [switch]$Stages,           # print every "## load:" line, not only the slowest ten
    [switch]$CacheCheck,       # the cache gives what would be worked out (see above)
    [string]$BuildDir = "C:\dev\_build\gta-loco",
    [string]$Config = "RelWithDebInfo",
    [string]$Env = ""          # extra switches for every run: "NAME=value,NAME2=value"
)
# Warm load budgets, seconds from start to exit (one second of it is the run itself), set
# 2026-12-04 at about 1.4 times what was measured on a quiet machine (docs/carregamento.md), when
# the animations alone took 7 to 9 s of it (0.2 s from the cache since 2026-12-07). And the first ten frames after "ready": under 2 s (work
# left over from the load shows there: the cars' levels of detail took 2.8 s).
$Budgets = @{ test = 17; forest = 16; islands = 15; water = 15; police = 17; city = 19 }
$FirstFramesBudget = 2.0

$exe = "$BuildDir\$Config\loco_lab.exe"
if (-not (Test-Path $exe)) { "no $exe"; exit 2 }
$run = "$BuildDir\run"
$env:LOCO_QUIT_AT = "1"
Remove-Item env:LOCO_STATS, env:LOCO_DEMO, env:LOCO_RECORD, env:LOCO_CAPTURE, env:LOCO_TOUR -ErrorAction SilentlyContinue
$extra = @()
foreach ($pair in ($Env -split ',' | Where-Object { $_ })) {
    $k, $v = $pair -split '=', 2
    Set-Item "env:$k" $v
    $extra += $k
}
$failed = $false
$rows = @()
if ($CacheCheck) {
    Push-Location $run
    try {
        foreach ($level in $Levels) {
            if ($level -eq "test") { Remove-Item env:LOCO_LEVEL -ErrorAction SilentlyContinue } else { $env:LOCO_LEVEL = $level }
            $derived = Join-Path $run "cache\derived"
            $ref = $null
            foreach ($case in @("off", "gone", "warm", "spoiled")) {
                Remove-Item env:SE_CACHE -ErrorAction SilentlyContinue
                if ($case -eq "off") { $env:SE_CACHE = "0" }
                if ($case -eq "gone" -and (Test-Path $derived)) { Remove-Item -Recurse -Force $derived }
                $spoiled = 0
                if ($case -eq "spoiled") {
                    foreach ($f in (Get-ChildItem $derived -Recurse -File -Filter *.bin -ErrorAction SilentlyContinue)) {
                        $bytes = [System.IO.File]::ReadAllBytes($f.FullName)
                        if ($bytes.Length -lt 2) { continue }
                        $at = [int]($bytes.Length / 2)
                        $bytes[$at] = $bytes[$at] -bxor 0x5A
                        [System.IO.File]::WriteAllBytes($f.FullName, $bytes)
                        ++$spoiled
                    }
                }
                $out = & $exe 2>&1 | ForEach-Object { "$_" }
                $code = $LASTEXITCODE
                Remove-Item env:SE_CACHE -ErrorAction SilentlyContinue
                $d = $out | Select-String '## load \(to frame 10\): digest: ([0-9a-f]+) of (\d+) results' | Select-Object -First 1
                $c = $out | Select-String '## load \(to frame 10\): cache: (\d+) read .*?, (\d+) missed, (\d+) rejected, (\d+) written' | Select-Object -First 1
                if (-not $d -or -not $c -or $code -ne 0) {
                    "{0,-8} {1,-8} FAIL: exit {2}, no digest line" -f $level, $case, $code
                    $failed = $true
                    continue
                }
                $digest = $d.Matches[0].Groups[1].Value
                $results = [int]$d.Matches[0].Groups[2].Value
                $read, $missed, $rejected, $written = 1..4 | ForEach-Object { [int]$c.Matches[0].Groups[$_].Value }
                $why = @()
                if ($case -eq "off") {
                    $ref = $digest
                    if ($read -ne 0 -or $written -ne 0) { $why += "the cache was used with SE_CACHE=0" }
                } else {
                    if ($digest -ne $ref) { $why += "digest $digest, without the cache $ref" }
                    if ($case -eq "gone" -and $results -gt 0 -and $written -eq 0) { $why += "nothing written into a new folder" }
                    if ($case -eq "warm" -and $results -gt 0 -and $read -eq 0) { $why += "nothing read" }
                    if ($case -eq "spoiled" -and $spoiled -gt 0 -and $rejected -eq 0) { $why += "$spoiled files spoiled, none rejected" }
                }
                "{0,-8} {1,-8} digest {2} of {3,4} results; {4} read, {5} missed, {6} rejected, {7} written{8}{9}" -f $level, $case, $digest, $results, $read, $missed, $rejected, $written, $(if ($spoiled) { " ($spoiled spoiled)" } else { "" }), $(if ($why) { "  FAIL: " + ($why -join "; ") } else { "" })
                if ($why) { $failed = $true }
            }
        }
    } finally {
        Pop-Location
        Remove-Item env:LOCO_QUIT_AT, env:LOCO_LEVEL, env:SE_CACHE -ErrorAction SilentlyContinue
        foreach ($k in $extra) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
    }
    if ($failed) { "CACHE CHECK: FAIL"; exit 1 }
    "CACHE CHECK: OK"
    exit 0
}
Push-Location $run
# -Cold puts the caches aside (cache.kept) and gives them back at the end: emptied before every
# run, they were left holding only the last level's, and the next warm run baked the rest again
# (the test level's light: 15 s). A folder put aside by a run cut short is given back first.
$kept = Join-Path $run "cache.kept"
if (Test-Path $kept) {
    if (Test-Path "cache") { Remove-Item -Recurse -Force "cache" }
    Rename-Item $kept "cache"
}
if ($Cold -and (Test-Path "cache")) { Rename-Item "cache" "cache.kept" }
try {
    foreach ($level in $Levels) {
        for ($i = 1; $i -le $Runs; ++$i) {
            if ($Cold -and (Test-Path "cache")) { Remove-Item -Recurse -Force "cache" }
            if ($level -eq "test") { Remove-Item env:LOCO_LEVEL -ErrorAction SilentlyContinue } else { $env:LOCO_LEVEL = $level }
            $watch = [System.Diagnostics.Stopwatch]::StartNew()
            $out = & $exe 2>&1 | ForEach-Object { "$_" }
            $code = $LASTEXITCODE
            $watch.Stop()
            $total = $watch.Elapsed.TotalSeconds
            $ready = ($out | Select-String '## start: ready in ([\d.]+) s' | Select-Object -First 1)
            $readyS = if ($ready) { [double]$ready.Matches[0].Groups[1].Value } else { -1 }
            $f1 = ($out | Select-String '## start: frame 1 at ([\d.]+) s' | Select-Object -First 1)
            $f10 = ($out | Select-String '## start: frame 10 at ([\d.]+) s' | Select-Object -First 1)
            $firstFrames = if ($f1 -and $f10) { [double]$f10.Matches[0].Groups[1].Value - [double]$f1.Matches[0].Groups[1].Value } else { -1 }
            "{0,-8} run {1}: {2,6:F2} s to exit, ready in {3,6:F2} s, exit {4}{5}" -f $level, $i, $total, $readyS, $code, $(if ($Cold) { " (cold)" } else { "" })
            $loads = $out | Where-Object { $_ -match '^## load: ' }
            # (The game prints them slowest first.)
            if ($Stages) { $loads | ForEach-Object { "    $_" } } else { $loads | Select-Object -First 12 | ForEach-Object { "    $_" } }
            # What was still loaded between "ready" and the tenth frame.
            if ($Stages) { $out | Where-Object { $_ -match '^## load \((first frames|to frame 10)\)' } | ForEach-Object { "    $_" } }
            $out | Where-Object { $_ -match '^## (start|exit):' } | ForEach-Object { "    $_" }
            $out | Where-Object { $_ -match '\[error\]|\[critical\]' } | Select-Object -First 5 | ForEach-Object { "    $_" }
            $rows += [pscustomobject]@{ level = $level; run = $i; total = $total; ready = $readyS; first = $firstFrames; code = $code }
            if ($code -ne 0) { $failed = $true }
            if ($Budget -and -not $Cold -and $Budgets.ContainsKey($level) -and $total -gt $Budgets[$level]) {
                "    OVER BUDGET: {0:F2} s > {1} s" -f $total, $Budgets[$level]
                $failed = $true
            }
            if ($Budget -and ($firstFrames -lt 0 -or $firstFrames -gt $FirstFramesBudget)) {
                "    FIRST FRAMES OVER BUDGET: frames 1 to 10 took {0:F2} s (budget {1} s)" -f $firstFrames, $FirstFramesBudget
                $failed = $true
            }
        }
    }
} finally {
    if (Test-Path $kept) {
        if (Test-Path "cache") { Remove-Item -Recurse -Force "cache" }
        Rename-Item $kept "cache"
    }
    Pop-Location
    Remove-Item env:LOCO_QUIT_AT, env:LOCO_LEVEL -ErrorAction SilentlyContinue
    foreach ($k in $extra) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
}
""
"level     total(s)  ready(s)  frames 1-10(s)"
$rows | ForEach-Object { "{0,-8} {1,8:F2} {2,9:F2} {3,15:F2}" -f $_.level, $_.total, $_.ready, $_.first }
if ($failed) { "LOAD TIMES: FAIL"; exit 1 }
"LOAD TIMES: OK"
