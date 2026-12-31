# GET ROBOT LOGS - copies every new log from the Control Hub to the laptop folder  Downloads\ROBOT_LOGS
#
#   ONE COMMAND (Android Studio Terminal, in the project folder):
#       powershell -ExecutionPolicy Bypass -File tools\get_logs.ps1
#   or just double-click  get_logs.bat  in the project folder.
#
#   NO WIRE: connect the laptop's Wi-Fi to the ROBOT's Wi-Fi (the Control Hub network, same one the Driver Station
#   uses), with the robot ON and NO OpMode running. A USB cable also works.
#
#   1. finds adb (PATH, else the Android Studio SDK) and the Control Hub (USB, or Wi-Fi 192.168.43.1:5555)
#   2. finds the log folders on the hub (robotlogs + logs, in the storage root or in FIRST\)
#   3. copies every log the laptop does not have yet (or only partly) into Downloads\ROBOT_LOGS (one folder, all logs)
#      -> the laptop KEEPS ALL logs, nothing on the laptop is ever deleted
#   4. checks each copy (same size as on the hub), then deletes it on the hub - EXCEPT the newest log,
#      which always stays on the hub. A log whose copy failed is never deleted.
#      -> the hub stays almost empty (no load on it); it only ever works while you run this, never during a match.
#   5. prints the new logs and opens the folder.

param(
    [string]$Dest = (Join-Path (Join-Path $env:USERPROFILE "Downloads") "ROBOT_LOGS"),
    [switch]$NoOpen
)
$ErrorActionPreference = "Continue"   # adb writes to stderr; never stop on that
New-Item -ItemType Directory -Force -Path $Dest | Out-Null

# ---- one time: logs from the old laptop folders (Downloads\robotlogs, Downloads\logs) are copied in too ----
$downloads = Join-Path $env:USERPROFILE "Downloads"
foreach ($old in @("robotlogs", "logs")) {
    $dir = Join-Path $downloads $old
    if (Test-Path $dir) {
        Get-ChildItem $dir -Filter *.csv | ForEach-Object {
            $to = Join-Path $Dest $_.Name
            if (-not (Test-Path $to)) { Copy-Item $_.FullName $to }
        }
    }
}

# ---- adb ----
$adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
if (-not $adb) {
    $sdk = Join-Path $env:LOCALAPPDATA "Android\Sdk\platform-tools\adb.exe"
    if (Test-Path $sdk) { $adb = $sdk } else { Write-Host "adb not found (Android Studio -> SDK Manager -> SDK Tools -> Android SDK Platform-Tools)" -ForegroundColor Red; exit 1 }
}

# ---- device: USB first, else the robot Wi-Fi ----
function Devices { @(& $adb devices 2>$null | Select-String "\tdevice$" | ForEach-Object { ($_ -split "\t")[0] }) }
$devices = Devices
if ($devices.Count -eq 0) {
    Write-Host "No USB device - connecting over the robot Wi-Fi (192.168.43.1:5555) ..."
    & $adb connect 192.168.43.1:5555 2>$null | Out-Null
    Start-Sleep -Seconds 2
    $devices = Devices
}
if ($devices.Count -eq 0) {
    Write-Host "Control Hub not found. Join the ROBOT Wi-Fi on the laptop (or plug in USB), robot ON, then run again." -ForegroundColor Red
    exit 1
}
$serial = $devices[0]
if ($devices.Count -gt 1) {
    $hub = $devices | Where-Object { $_ -like "192.168.43.1*" } | Select-Object -First 1
    if ($hub) { $serial = $hub }
    Write-Host "More than one device - using $serial" -ForegroundColor Yellow
}
function Adb { & $adb -s $serial @args 2>$null }
Write-Host "Control Hub: $serial"

# ---- log folders on the hub ----
$candidates = @("/sdcard/FIRST/robotlogs", "/sdcard/robotlogs", "/storage/emulated/0/FIRST/robotlogs", "/storage/emulated/0/robotlogs",
                "/sdcard/FIRST/logs", "/sdcard/logs", "/storage/emulated/0/FIRST/logs", "/storage/emulated/0/logs")
$seen = @{}
$total = 0; $copied = @()
foreach ($remote in $candidates) {
    $exists = (Adb shell "[ -d $remote ] && echo yes") -join ""
    if ($exists.Trim() -ne "yes") { continue }
    $real = ((Adb shell "readlink -f $remote") -join "").Trim()   # same folder under two names -> only once
    if ($real -and $seen.ContainsKey($real)) { continue }
    $seen[$real] = $true

    # newest first
    $names = @(Adb shell "ls -t $remote" | ForEach-Object { $_.Trim() } | Where-Object { $_ -like "*.csv" })
    if ($names.Count -eq 0) { continue }
    Write-Host "$remote : $($names.Count) log(s) on the hub"

    for ($i = 0; $i -lt $names.Count; $i++) {
        $n = $names[$i]
        $sz = ((Adb shell "stat -c %s '$remote/$n'") -join "").Trim()
        if ($sz -notmatch '^\d+$') { Write-Host "  skip    $n (cannot read its size)" -ForegroundColor Yellow; continue }
        $hubSize = [long]$sz
        $file = Join-Path $Dest $n
        $have = (Test-Path $file) -and ((Get-Item $file).Length -eq $hubSize)
        if (-not $have) {
            Adb pull "$remote/$n" "$file" | Out-Null
            $have = (Test-Path $file) -and ((Get-Item $file).Length -eq $hubSize)
            if ($have) { Write-Host "  copied  $n" -ForegroundColor Green; $total++; $copied += $n }
            else       { Write-Host "  FAILED  $n (kept on the hub)" -ForegroundColor Red; continue }
        }
        if ($i -eq 0) { continue }                               # newest always stays on the hub
        Adb shell "rm '$remote/$n'" | Out-Null                    # safe on the laptop -> off the hub
    }
}

Write-Host ""
Write-Host "$total new log(s) copied to $Dest" -ForegroundColor Cyan
if ($copied.Count -gt 0) { $copied | ForEach-Object { Write-Host "  $_" } }
if (-not $NoOpen) { explorer.exe "$Dest" }
