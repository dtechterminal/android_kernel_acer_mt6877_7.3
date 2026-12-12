#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Add the CONN/Wi-Fi consumer DT (mt6877-m3-conn.dtso) to the migrated Acer M3
# board DTB. Needs dtc and fdtoverlay from scripts/dtc (DTC, FDTOVERLAY) and
# fdtget and fdtput from dtc's tools (FDTGET, FDTPUT).
set -euo pipefail

source_dtb=${1:?Usage: apply-m3-conn-dtb.sh board.dtb out.dtb}
output_dtb=${2:?Usage: apply-m3-conn-dtb.sh board.dtb out.dtb}
here=$(dirname -- "$(readlink -f -- "$0")")
DTC=${DTC:-dtc}
FDTOVERLAY=${FDTOVERLAY:-fdtoverlay}
FDTGET=${FDTGET:-fdtget}
FDTPUT=${FDTPUT:-fdtput}

test "$("$FDTGET" -ts "$source_dtb" / compatible)" = 'mediatek,MT6877'
for label in scpsys infracfg_ao_clk main_pmic consys wifi consys_mem wifi_mem; do
    "$FDTGET" -ts "$source_dtb" /__symbols__ "$label" > /dev/null
done
if "$FDTGET" -ts "$source_dtb" /__symbols__ connfem > /dev/null 2>&1; then
    echo "board DTB already has connfem" >&2
    exit 1
fi

work=$(mktemp -d -- "${output_dtb}.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
"$DTC" -q -@ -I dts -O dtb -o "$work/conn.dtbo" "$here/mt6877-m3-conn.dtso"
"$FDTOVERLAY" -i "$source_dtb" -o "$work/out.dtb" "$work/conn.dtbo"

dtb=$work/out.dtb
path() { "$FDTGET" -ts "$dtb" /__symbols__ "$1"; }

# An overlay cannot delete properties. The stock consys carries
# clocks = <&scpsys 7> (clock-names "conn"), but scpsys registers no clocks
# and the mt6877 conninfra never takes one. fw_devlink still turns the
# phandle into a device link to scpsys. Once scpsys is "simple-mfd",
# simple-pm-bus matches it and declines it (-ENODEV), which leaves scpsys
# can_match but unbound. fw_devlink never relaxes a link to such a
# supplier, so consys would defer on every probe attempt.
"$FDTPUT" -d "$dtb" "$(path consys)" clocks
"$FDTPUT" -d "$dtb" "$(path consys)" clock-names
scpsys=$(path scpsys)
pd=$scpsys/power-controller
regs=$(path main_pmic)/regulators
consys=$(path consys)
test "$("$FDTGET" -ts "$dtb" "$scpsys" compatible)" = 'mediatek,mt6877-scpsys syscon simple-mfd'
test "$("$FDTGET" -ts "$dtb" "$pd" compatible)" = 'mediatek,mt6877-power-controller'
test "$("$FDTGET" -tx "$dtb" "$pd" access-controllers)" = \
     "$("$FDTGET" -tx "$dtb" "$(path infracfg_ao_clk)" phandle)"
test "$("$FDTGET" -tx "$dtb" "$pd/power-domain@0" reg)" = 0
pd_phandle=$("$FDTGET" -tx "$dtb" "$pd" phandle)
test "$("$FDTGET" -tx "$dtb" "$consys" power-domains)" = "$pd_phandle 0"
test "$("$FDTGET" -tx "$dtb" "$consys" pmic)" = \
     "$("$FDTGET" -tx "$dtb" "$(path main_pmic)" phandle)"
for supply in vcn13:ldo_vcn13 vcn18:ldo_vcn18 vcn33_1_bt:ldo_vcn33_1_bt \
              vcn33_1_wifi:ldo_vcn33_1_wifi vcn33_2_wifi:ldo_vcn33_2_wifi; do
    test "$("$FDTGET" -tx "$dtb" "$consys" "${supply%%:*}-supply")" = \
         "$("$FDTGET" -tx "$dtb" "$regs/${supply#*:}" phandle)"
done
test -n "$("$FDTGET" -tx "$dtb" "$(path consys)" memory-region)"
if "$FDTGET" -p "$dtb" "$consys" | grep -qx -e clocks -e clock-names; then
    echo "consys still has clocks/clock-names" >&2
    exit 1
fi
test "$("$FDTGET" -ts "$dtb" /connfem@18000000 compatible)" = \
     'mediatek,mt6877-connfem mediatek,connfem'
test "$("$FDTGET" -ts "$dtb" "$regs/ldo_vemc_1" regulator-name)" = vemc
mv -- "$dtb" "$output_dtb"
