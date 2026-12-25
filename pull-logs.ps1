# Copy the robot's CSV logs from the Control Hub to this computer, then delete them on the hub to free its storage.
#
#   .\pull-logs.ps1             copy, check every copy, delete the checked ones on the hub
#   .\pull-logs.ps1 -CopyOnly   copy and check only: nothing is deleted
#
# The logs go to robot-logs\<day>\ in this project (not in git). A log is deleted on the hub only after its copy here has
# the same MD5 checksum. Only our own logs (33541_*.csv) are deleted: no settings, nothing of the FTC SDK.
# What the robot learned (settings/33541_*) is copied too, to robot-logs\settings\<time>\, when it is not the same as in the newest copy
# there. On the hub the settings are only read.
# Refuses while an OpMode is running (its log is still growing).
#
# Needs: the Control Hub connected over USB (or adb over Wi-Fi) and Android Studio's SDK installed.
# If Windows blocks the script: powershell -ExecutionPolicy Bypass -File .\pull-logs.ps1
param([switch]$CopyOnly, [string]$Adb, [string]$To)

$ErrorActionPreference = 'Continue'
function Say($msg) { Write-Host "[logs] $msg" }

$hubDir = '/sdcard/FIRST/data'
$hubSettings = '/sdcard/FIRST/settings'
if (-not $To) { $To = Join-Path $PSScriptRoot 'robot-logs' }
if (-not $Adb) {
    $sdk = if ($env:ANDROID_HOME) { $env:ANDROID_HOME } else { Join-Path $env:LOCALAPPDATA 'Android\Sdk' }
    $Adb = Join-Path $sdk 'platform-tools\adb.exe'
}
if (-not (Test-Path $Adb)) { Say "FAIL: adb not found at $Adb"; exit 1 }

# --- hub connected? Only a Control Hub: the Driver Hub shows up over adb too.
$devices = @(& $Adb devices -l 2>$null | Where-Object { $_ -match '^\S+\s+device\s' })
$hub = @($devices | Where-Object { $_ -match 'model:Control_Hub' })
if ($hub.Count -eq 0) {
    if ($devices -match 'model:Driver_Hub') { Say 'FAIL: this is the DRIVER Hub. Plug the USB cable into the CONTROL Hub.' }
    else { Say 'FAIL: Control Hub not connected over adb (plug in USB)' }
    exit 1
}
$env:ANDROID_SERIAL = ($hub[0] -split '\s+')[0]      # every adb command below goes to this hub

# Our logs on the hub: name -> size (bytes), or $null when the hub didn't answer.
function Get-HubLogs {
    $out = @(& $Adb shell "cd $hubDir && for f in 33541_*.csv; do [ -f `$f ] && stat -c '%s %n' `$f; done; echo END" 2>$null)
    if (-not ($out | Where-Object { $_.Trim() -eq 'END' })) { return $null }
    $logs = @{}
    foreach ($line in $out) {
        # nothing but this kind of name is ever copied or deleted
        if ($line.Trim() -match '^(\d+) (33541_[A-Za-z0-9_-]+\.csv)$') { $logs[$Matches[2]] = [long]$Matches[1] }
    }
    return $logs
}
function Get-HubFree {
    # last line: filesystem, size, used, free, ... (the hub's own storage; the header alone comes for /sdcard)
    $c = ("$(@(& $Adb shell "df -h /data" 2>$null) | Where-Object { $_.Trim() } | Select-Object -Last 1)").Trim() -split '\s+'
    if ($c.Count -ge 4 -and $c[3] -match '^\d') { $c[3] } else { '?' }
}
function Get-Md5($file) { (Get-FileHash $file -Algorithm MD5).Hash.ToLower() }

# --- OpMode running? (a log that grows; the hub has no clock battery, so sizes are compared, not times)
$first = Get-HubLogs
Start-Sleep -Milliseconds 2500
$logs = Get-HubLogs
if ($null -eq $first -or $null -eq $logs) { Say 'FAIL: lost the connection to the hub (check the cable and the plugs). Nothing deleted.'; exit 1 }
foreach ($name in $logs.Keys) {
    if ($first[$name] -ne $logs[$name]) { Say "REFUSED: an OpMode is running ($name is still growing). Stop it first."; exit 2 }
}

# --- the settings: what the shooter, the camera and the odometry learned. Copied, never changed or deleted on the hub
function Copy-Settings {
    $there = @{}
    $out = @(& $Adb shell "cd $hubSettings && md5sum 33541_*; echo END" 2>$null)
    if (-not ($out | Where-Object { $_.Trim() -eq 'END' })) { return $false }
    foreach ($line in $out) {
        if ($line.Trim() -match '^([0-9a-f]{32})\s+\*?(33541_[A-Za-z0-9_.-]+)$' -and $Matches[2] -notlike '*.new') { $there[$Matches[2]] = $Matches[1] }
    }
    if ($there.Count -eq 0) { Say 'No settings of ours on the hub.'; return $true }
    $all = Join-Path $To 'settings'
    $last = Get-ChildItem $all -Directory -ErrorAction SilentlyContinue | Where-Object { $_.Name -match '^\d{4}-\d\d-\d\d_\d{6}$' } | Sort-Object Name | Select-Object -Last 1
    if ($last) {
        $files = @(Get-ChildItem $last.FullName -File)
        if ($files.Count -eq $there.Count -and @($files | Where-Object { $there[$_.Name] -ne (Get-Md5 $_.FullName) }).Count -eq 0) {
            Say "Settings: the same as in settings\$($last.Name)"; return $true
        }
    }
    # in a folder that gets its name only when every file in it was checked
    $name = Get-Date -Format 'yyyy-MM-dd_HHmmss'
    $part = Join-Path $all "$name.part"
    New-Item -ItemType Directory -Force $part | Out-Null
    foreach ($f in ($there.Keys | Sort-Object)) {
        $copy = Join-Path $part $f
        & $Adb pull "$hubSettings/$f" $copy 2>$null | Out-Null
        if (-not (Test-Path $copy) -or (Get-Md5 $copy) -ne $there[$f]) { Say "$f : the copy is not the same"; return $false }
    }
    Rename-Item $part $name
    Say "$($there.Count) settings files copied to $(Join-Path $all $name)"
    return $true
}
$settingsOk = Copy-Settings
if (-not $settingsOk) { Say 'FAIL: the settings were not copied. Run it again.' }

if ($logs.Count -eq 0) { Say "No logs on the hub. Free space there: $(Get-HubFree)"; if ($settingsOk) { exit 0 } else { exit 3 } }
$mb = ($logs.Values | Measure-Object -Sum).Sum / 1MB
Say ('{0} logs on the hub, {1:n1} MB. Free space there: {2}' -f $logs.Count, $mb, (Get-HubFree))

# --- copy and check; a log is deleted only after its own copy was checked, so a pulled cable costs nothing
$md5 = @{}
foreach ($line in @(& $Adb shell "cd $hubDir && md5sum 33541_*.csv" 2>$null)) {
    if ($line.Trim() -match '^([0-9a-f]{32})\s+\*?(33541_[A-Za-z0-9_-]+\.csv)$') { $md5[$Matches[2]] = $Matches[1] }
}
$copied = 0; $deleted = 0; $freed = 0; $failed = @(); $ready = @()
# Deletes the checked ones on the hub, 40 at a time.
function Remove-Ready {
    $names = $script:ready; $script:ready = @()
    if ($names.Count -eq 0) { return }
    $out = @(& $Adb shell "cd $hubDir && for f in $($names -join ' '); do rm `$f && echo GONE `$f; done" 2>$null) | ForEach-Object { $_.Trim() }
    foreach ($name in $names) {
        if ($out -contains "GONE $name") { $script:deleted++; $script:freed += $logs[$name] }
        else { $script:failed += $name; Say "$name : copied, but the hub couldn't delete it" }
    }
}
foreach ($name in ($logs.Keys | Sort-Object)) {
    $there = $md5[$name]
    if (-not $there) { $failed += $name; Say "$name : the hub didn't answer, kept there"; continue }
    $day = if ($name -match '_(\d{4})(\d\d)(\d\d)_\d{6}\.csv$') { "$($Matches[1])-$($Matches[2])-$($Matches[3])" } else { 'other' }
    $dir = Join-Path $To $day
    New-Item -ItemType Directory -Force $dir | Out-Null

    # Already here from an earlier run? Another log with the same name (the hub's clock was wrong) gets a number.
    $file = Join-Path $dir $name; $n = 2
    while ((Test-Path $file) -and (Get-Md5 $file) -ne $there) {
        $file = Join-Path $dir ($name -replace '\.csv$', "-$n.csv"); $n++
    }
    if (-not (Test-Path $file)) {
        $part = "$file.part"
        & $Adb pull "$hubDir/$name" $part 2>$null | Out-Null
        if (-not (Test-Path $part) -or (Get-Md5 $part) -ne $there) {
            Remove-Item $part -ErrorAction SilentlyContinue
            $failed += $name; Say "$name : the copy is not the same, kept on the hub"; continue
        }
        Move-Item $part $file
        $copied++
    }
    if ($CopyOnly) { continue }
    $ready += $name
    if ($ready.Count -ge 40) { Remove-Ready }
}
Remove-Ready

Say "$copied new logs copied to $To"
if ($CopyOnly) { Say 'Nothing deleted on the hub (-CopyOnly).' }
else { Say ('{0} logs deleted on the hub: {1:n1} MB freed. Free space there now: {2}' -f $deleted, ($freed / 1MB), (Get-HubFree)) }
if ($failed.Count -gt 0) { Say "FAIL: $($failed.Count) logs not finished, see above. Run it again."; exit 3 }
if (-not $settingsOk) { Say 'FAIL: the logs are done, the settings are not. Run it again.'; exit 3 }
Say 'DONE'
