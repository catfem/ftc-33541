#!/bin/sh
# Build + run the burst simulator against the REAL robot code (Git Bash, from anywhere):
#   sh tools/physim/run.sh learn 40 1 12.9 [-Dname=value ...]
# Needs a JDK (Android Studio's jbr works) and the FTC SDK jars, which Gradle downloads on the
# first Android Studio build. Output classes go to tools/physim/out (git-ignored).
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
JBR="${JAVA_HOME:-/c/Program Files/Android/Android Studio/jbr}"
OUT="$ROOT/tools/physim/out"
TC="$ROOT/TeamCode/src/main/java/org/firstinspires/ftc/teamcode"
SDK="${ANDROID_HOME:-$LOCALAPPDATA/Android/Sdk}"

jar() {  # newest Gradle copy of an FTC SDK library's classes.jar
  j=$(ls -t $(find "$HOME/.gradle/caches" -path "*transformed/$1-*/jars/classes.jar" 2>/dev/null) 2>/dev/null | head -1)
  [ -n "$j" ] || { echo "FTC SDK jar $1 not found: build the project once in Android Studio" >&2; exit 1; }
  cygpath -w "$j"
}
CP="$(jar RobotCore);$(jar Hardware);$(jar FtcCommon);$(cygpath -w "$SDK/platforms/android-30/android.jar")" || exit 1

rm -rf "$OUT" && mkdir -p "$OUT"
"$JBR/bin/javac" -nowarn -encoding UTF-8 -cp "$CP" -d "$OUT" "$TC/RobotConstants.java" \
  "$TC"/control/*.java "$TC"/subsystems/*.java "$TC"/tuning/*.java "$TC"/web/*.java "$ROOT/tools/physim/PhySim2.java" || exit 1

# -D options must come before the class name, the mode / numbers after it.
OPTS=""; ARGS=""
for a in "$@"; do case "$a" in -D*) OPTS="$OPTS $a" ;; *) ARGS="$ARGS $a" ;; esac; done
exec "$JBR/bin/java" -cp "$(cygpath -w "$OUT");$CP" $OPTS PhySim2 $ARGS
