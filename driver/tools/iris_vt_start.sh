#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Run once on a fresh, opted-in boot. A failed stage never triggers a retry.
set -eu
PATH=/usr/bin:/bin:/usr/sbin:/sbin
export PATH
fail() { echo "Iris: $*" >&2; exit 1; }
case "${1-}" in
    h264) stages="13"; mask=1 ;;
    all)  stages="13 14 15"; mask=7 ;;
    *) fail "usage: sudo sh tools/iris_vt_start.sh h264|all" ;;
esac
[ "$#" = 1 ] && [ "$(id -u)" = 0 ] || fail "expected one argument and root"
sysctl -n kern.bootargs | tr ' ' '\n' | grep -qx gk-vfw=1 || fail "requires gk-vfw=1"
[ "$(sysctl -n kern.gaokun_vt_info)" = 'GK3VT off, verified mask=0' ] ||
    fail "requires a fresh --iris-vt boot"
require_fields() {
    for field in "$@"; do
        case " $row " in
            *" $field "*) ;;
            *) fail "expected $field at stage $stage. Check kern.gaokun_video_info" ;;
        esac
    done
}
probe() {
    stage=$1
    key=power
    if [ "$stage" = 1 ]; then key=probe; fi
    sysctl -w "kern.gaokun_video_$key=$stage" >/dev/null ||
        fail "stage $stage failed. Check kern.gaokun_video_info"
    row=$(sysctl -n kern.gaokun_video_info)
    require_fields "st=$stage" smmu=1 fsr=0
    if [ "$stage" -ge 2 ]; then
        require_fields result=0 off=1 gf=0 pin=0 live=0 hold=0 err=0
    fi
    if [ "$stage" -ge 4 ]; then require_fields rel=1 res=1; fi
    if [ "$stage" -ge 5 ]; then require_fields hwoff=1 back=1; fi
    if [ "$stage" = 6 ]; then require_fields sessions=2; fi
    if [ "$stage" -ge 13 ]; then
        require_fields sessions=3 verified=12 exact=1 matches=f rebind=2 hwmode=f
    fi
    echo "Iris stage $stage OK"
}
for s in 1 2 3 4 5 6; do probe "$s"; done
for s in $stages; do
    for round in 1 2 3; do probe "$s"; done
done
[ "$(sysctl -n kern.gaokun_vt_info)" = "GK3VT off, verified mask=$mask" ] ||
    fail "codec qualification changed"
stage=16
sysctl -w kern.gaokun_video_power=16 >/dev/null
row=$(sysctl -n kern.gaokun_vt_info)
require_fields up=1 "mask=$mask" fault=0 errno=0 pv=2
echo "$row"
