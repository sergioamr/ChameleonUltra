#!/bin/bash
# Host test of the FDX-B ADC pipeline: dipdetect.c + diphase.c + fdxb.c on synthetic signals.
set -e
cd "$(dirname "$0")"
L=../../src/rfid/nfctag/lf
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
gcc -O1 -Wall -Wextra -Werror -Istub -I$L -I$L/.. -I$L/protocols -o "$OUT/harness" harness.c \
    $L/utils/dipdetect.c $L/utils/diphase.c $L/protocols/fdxb.c

# ISO test transponder 999 000000112233 (the example frame in fdxb.c's client tests)
FRAME=966D8000039F0001123B000000
fail=0
check() {  # name expected args...
    local name=$1 want=$2; shift 2
    python3 gen_signal.py "$OUT/$name.bin" "$@"
    got=$("$OUT/harness" "$OUT/$name.bin" 2>/dev/null | awk '{print $2}')
    if [ "$got" = "$want" ]; then echo "ok   $name"; else echo "FAIL $name: got '$got', want '$want'"; fail=1; fi
}
want=$(echo $FRAME | tr 'A-F' 'a-f')
check clean      "$want" $FRAME
check noisy      "$want" $FRAME --noise 12
check jitter     "$want" $FRAME --noise 8 --jitter
check noise_only "-"     noise
exit $fail
