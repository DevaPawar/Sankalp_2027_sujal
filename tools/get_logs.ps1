# GET ROBOT LOGS - copies every new log from the Control Hub to the laptop, then cleans the hub.
#
#   Run from the project folder (Android Studio Terminal):
#       powershell -ExecutionPolicy Bypass -File tools\get_logs.ps1
#
#   1. finds adb (PATH, else the Android Studio SDK) and the Control Hub (USB, or Wi-Fi 192.168.43.1:5555)
#   2. finds the log folders on the hub (robotlogs + logs, in the storage root or in FIRST\)
#   3. copies every log the laptop does not have yet (or has only partly) to Downloads\robotlogs (Downloads\logs)
#      -> the laptop KEEPS ALL logs, nothing on the laptop is ever deleted
#   4. checks each copy (same size as on the hub), then deletes it on the hub - EXCEPT the newest log,
#      which always stays on the hub. A log whose copy failed is never deleted.
#   5. prints the newest log and opens the folder.

param(
    [string]$Dest = (Join-Path $env:USERPROFILE "Downloads"),
    [switch]$NoOpen
)
$ErrorActionPreference = "Continue"   # adb writes to stderr; never stop on that

# ---- adb ----
$adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
if (-not $adb) {
    $sdk = Join-Path $env:LOCALAPPDATA "Android\Sdk\platform-tools\adb.exe"
    if (Test-Path $sdk) { $adb = $sdk } else { Write-Host "adb not found (install Android SDK platform-tools)" -ForegroundColor Red; exit 1 }
}
function Adb { & $adb @args 2>$null }

# ---- device ----
$devices = @(Adb devices | Select-String "\tdevice$")
if ($devices.Count -eq 0) {
    Write-Host "No device on USB - trying the robot Wi-Fi (192.168.43.1:5555) ..."
    Adb connect 192.168.43.1:5555 | Out-Null
    Start-Sleep -Seconds 1
    $devices = @(Adb devices | Select-String "\tdevice$")
}
if ($devices.Count -eq 0) { Write-Host "Control Hub not found: plug in USB or join the robot Wi-Fi." -ForegroundColor Red; exit 1 }
if ($devices.Count -gt 1) { Write-Host "More than one device connected - unplug the Driver Station / phone and run again." -ForegroundColor Red; exit 1 }

# ---- log folders on the hub ----
$candidates = @("/sdcard/robotlogs", "/sdcard/FIRST/robotlogs", "/storage/emulated/0/robotlogs", "/storage/emulated/0/FIRST/robotlogs",
                 "/sdcard/logs", "/sdcard/FIRST/logs", "/storage/emulated/0/logs", "/storage/emulated/0/FIRST/logs")
$seen = @{}
$total = 0; $newest = $null
foreach ($remote in $candidates) {
    $exists = (Adb shell "[ -d $remote ] && echo yes") -join ""
    if ($exists.Trim() -ne "yes") { continue }
    $real = ((Adb shell "readlink -f $remote") -join "").Trim()   # same folder under two names -> only once
    if ($real -and $seen.ContainsKey($real)) { continue }
    $seen[$real] = $true
    $leaf = Split-Path $remote -Leaf                       # robotlogs / logs
    $local = Join-Path $Dest $leaf
    New-Item -ItemType Directory -Force -Path $local | Out-Null

    # newest first; name + size of every csv
    $names = @(Adb shell "ls -t $remote" | ForEach-Object { $_.Trim() } | Where-Object { $_ -like "*.csv" })
    if ($names.Count -eq 0) { continue }
    Write-Host "$remote : $($names.Count) log(s) on the hub"

    for ($i = 0; $i -lt $names.Count; $i++) {
        $n = $names[$i]
        $sz = ((Adb shell "stat -c %s '$remote/$n'") -join "").Trim()
        if ($sz -notmatch '^\d+$') { Write-Host "  skip    $n (cannot read its size)" -ForegroundColor Yellow; continue }
        $hubSize = [long]$sz
        $file = Join-Path $local $n
        $have = (Test-Path $file) -and ((Get-Item $file).Length -eq $hubSize)
        if (-not $have) {
            Adb pull "$remote/$n" "$file" | Out-Null
            $have = (Test-Path $file) -and ((Get-Item $file).Length -eq $hubSize)
            if ($have) { Write-Host "  copied  $n" -ForegroundColor Green; $total++ }
            else       { Write-Host "  FAILED  $n (kept on the hub)" -ForegroundColor Red; continue }
        }
        if ($i -eq 0) {
            if (-not $newest) { $newest = $file }               # newest of the first folder (robotlogs)
            continue                                             # newest always stays on the hub
        }
        Adb shell "rm '$remote/$n'" | Out-Null                    # safe on the laptop -> off the hub
    }
}

Write-Host ""
Write-Host "$total new log(s) copied to $Dest" -ForegroundColor Cyan
if ($newest) {
    Write-Host "NEWEST: $newest" -ForegroundColor Cyan
    if (-not $NoOpen) { explorer.exe /select,"$newest" }
} else {
    Write-Host "No logs found on the hub." -ForegroundColor Yellow
}
