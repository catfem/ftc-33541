# Build TeamCode and install it on the Control Hub over adb, like Android Studio's Run button.
#
#   .\install-robot.ps1          refuses while an OpMode is running (its shooter log is growing)
#   .\install-robot.ps1 -Force   installs anyway (the running OpMode stops: motors stop)
#
# Needs: the hub connected over USB (or adb over Wi-Fi), Android Studio installed (its JDK and
# SDK are used), and the project built once in Android Studio (the build runs --offline).
# If Windows blocks the script: powershell -ExecutionPolicy Bypass -File .\install-robot.ps1
param([switch]$Force)

$ErrorActionPreference = 'Continue'
$proj = $PSScriptRoot
function Say($msg) { Write-Host "[install] $msg" }

# --- tools
$sdk = if ($env:ANDROID_HOME) { $env:ANDROID_HOME } else { Join-Path $env:LOCALAPPDATA 'Android\Sdk' }
$adb = Join-Path $sdk 'platform-tools\adb.exe'
if (-not (Test-Path $adb)) { Say "FAIL: adb not found at $adb"; exit 1 }
if (-not $env:JAVA_HOME) { $env:JAVA_HOME = 'C:\Program Files\Android\Android Studio\jbr' }
# Gradle's local socket fails with the default (long) temp path on this laptop; a short one works.
$tmp = Join-Path $env:USERPROFILE 'gt'
New-Item -ItemType Directory -Force $tmp | Out-Null
$env:JAVA_TOOL_OPTIONS = "-Djava.io.tmpdir=$tmp -Djdk.net.unixdomain.tmpdir=$tmp"

# --- hub connected?
# Only a Control Hub: the Driver Hub shows up over adb too, and must never get the robot app.
$devices = @(& $adb devices -l 2>$null | Where-Object { $_ -match '^\S+\s+device\s' })
$hub = @($devices | Where-Object { $_ -match 'model:Control_Hub' })
if ($hub.Count -eq 0) {
    if ($devices -match 'model:Driver_Hub') { Say 'FAIL: this is the DRIVER Hub. Plug the USB cable into the CONTROL Hub.' }
    else { Say 'FAIL: Control Hub not connected over adb (plug in USB)' }
    exit 1
}
$env:ANDROID_SERIAL = ($hub[0] -split '\s+')[0]      # every adb command below goes to this hub

# --- OpMode running? (the newest shooter log grows every 0.5 s while one runs; the hub has no
#     clock battery, so file size is used, not time)
if (-not $Force) {
    $cmd = 'f=$(ls -t /sdcard/FIRST/data/33541_shooter_*.csv 2>/dev/null | head -1); [ $f ] && stat -c %s $f || echo 0'
    $s1 = (& $adb shell $cmd 2>$null | Out-String).Trim()
    Start-Sleep -Milliseconds 2500
    $s2 = (& $adb shell $cmd 2>$null | Out-String).Trim()
    # No number = the USB connection dropped in between; that is not a running OpMode (22 Dec 2026).
    if ($s1 -notmatch '^\d+$' -or $s2 -notmatch '^\d+$') {
        Say 'FAIL: lost the USB connection to the hub (check the cable and the plugs), no OpMode seen running.'
        exit 1
    }
    if ($s1 -ne $s2) {
        Say 'REFUSED: an OpMode is running (its log is still growing). Stop it first, or use -Force.'
        exit 2
    }
}

# --- build
Say 'building...'
$log = Join-Path $tmp 'build.txt'
$p = Start-Process -FilePath (Join-Path $proj 'gradlew.bat') `
        -ArgumentList '--offline', '-q', ':TeamCode:assembleDebug' `
        -WorkingDirectory $proj -NoNewWindow -PassThru `
        -RedirectStandardOutput $log -RedirectStandardError "$log.err"
# Not Start-Process -Wait: that also waits for child processes, and a freshly started Gradle
# daemon lives on for hours, so the script hung after a successful build (17 Dec 2026).
$null = $p.Handle          # keep the handle so ExitCode is readable after exit
$p.WaitForExit()
if ($p.ExitCode -ne 0) {
    Get-Content $log, "$log.err" | Where-Object { $_ -match 'error|What went wrong|\.java:' } |
        Select-Object -First 20 | ForEach-Object { Write-Host $_ }
    Say "FAIL: build failed (full output in $log and $log.err)"
    exit 3
}
$apk = Join-Path $proj 'TeamCode\build\outputs\apk\debug\TeamCode-debug.apk'

# --- install + restart the robot app
Say 'installing...'
$out = (& $adb install -r -t $apk 2>&1 | Out-String)
Write-Host $out.Trim()
if ($out -notmatch 'Success') { Say 'FAIL: install failed'; exit 4 }

Say 'restarting the robot app...'
& $adb shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.PermissionValidatorWrapper | Out-Null
$ver = (& git -C $proj log --oneline -1 2>$null | Out-String).Trim()
Say "DONE $ver"
