# Shared by enable.sh and disable.sh (sourced, not run).
# Sets ADB, SERIAL and PROP, and refuses to go on unless SERIAL is an emulator.

ADB="${ADB:-$HOME/Library/Android/sdk/platform-tools/adb}"
SERIAL="${ANDROID_SERIAL:-emulator-5554}"
PROP="wrap.com.example.inmoglassstreamer.reconstruction"
REMOTE_LIB=/data/local/tmp/libsvehide.so

adb_() { "$ADB" -s "$SERIAL" "$@"; }

require_emulator() {
    case "$SERIAL" in
        emulator-*) ;;
        *) echo "Refusing to run: $SERIAL is not an emulator serial (emulator-NNNN)." >&2; exit 1 ;;
    esac
    # The serial alone isn't proof: ask the device. Emulators set ro.kernel.qemu / ro.boot.qemu to 1.
    local qemu
    qemu="$(adb_ shell 'getprop ro.kernel.qemu; getprop ro.boot.qemu' 2>/dev/null | tr -d '\r' | tr '\n' ' ')"
    case "$qemu" in
        *1*) ;;
        *) echo "Refusing to run: $SERIAL doesn't report itself as an emulator." >&2; exit 1 ;;
    esac
}
