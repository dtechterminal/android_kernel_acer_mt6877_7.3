#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Convert the archived Acer M3 board DTB using fdtget/fdtput from dtc.
set -euo pipefail

source_dtb=${1:?Usage: migrate-m3-dtb.sh stock.dtb migrated.dtb}
output_dtb=${2:?Usage: migrate-m3-dtb.sh stock.dtb migrated.dtb}
test "$(fdtget -ts "$source_dtb" / compatible)" = 'mediatek,MT6877'
dtb=$(mktemp -- "${output_dtb}.XXXXXXXX")
trap 'rm -f -- "$dtb"' EXIT
cp -- "$source_dtb" "$dtb"
chmod u+w "$dtb"

pio=/pinctrl
test "$(fdtget -ts "$dtb" "$pio" compatible)" = mediatek,mt6877-pinctrl
banks=(/gpio@10005000 /iocfg_rm@11c20000 /iocfg_rb@11c30000 /iocfg_bm@11d10000
       /iocfg_bl@11d30000 /iocfg_br@11d40000 /iocfg_lm@11e20000 /iocfg_rt@11ea0000
       /iocfg_tl@11f30000 /eint@1000b000)
addresses=()
for bank in "${banks[@]}"; do
    read -r -a reg <<< "$(fdtget -tx "$dtb" "$bank" reg)"
    test "${#reg[@]}" = 4
    addresses+=("${reg[@]}")
done
fdtput -tx "$dtb" "$pio" reg "${addresses[@]}"
fdtput -ts "$dtb" "$pio" reg-names gpio iocfg_rm iocfg_rb iocfg_bm iocfg_bl \
    iocfg_br iocfg_lm iocfg_rt iocfg_tl eint
fdtput -tx "$dtb" "$pio" '#address-cells' 0
fdtput -d "$dtb" "$pio" reg_bases reg_base_eint pins-are-numbered

# Both archived MSDC groups use DRV_GRP4, whose raw encoding is (mA / 2) - 1.
for state in mmc0default mmc0@0 mmc0@1 mmc1default mmc1@0 mmc1@1; do
    for group in $(fdtget -l "$dtb" "$pio/$state"); do
        node="$pio/$state/$group"
        if raw=$(fdtget -tu "$dtb" "$node" drive-strength 2>/dev/null); then
            test "$raw" -ge 0 && test "$raw" -le 7
            fdtput -tu "$dtb" "$node" drive-strength "$((2 * (raw + 1)))"
        fi
    done
done
emmc=/mmc@11230000
test "$(fdtget -ts "$dtb" "$emmc" clock-names)" = 'source hclk source_cg crypto_clk'
fdtput -ts "$dtb" "$emmc" clock-names source hclk source_cg crypto
fdtput -d "$dtb" "$emmc" vcore-supply mediatek,cqhci
fdtput "$dtb" "$emmc" supports-cqe

# The MT6359 MFD detects the P variant from the chip ID. Keep the board IRQ.
pmic=/pwrap@10026000/mt6359-pmic
test "$(fdtget -ts "$dtb" "$pmic" compatible)" = mediatek,mt6359-pmic
fdtput -ts "$dtb" "$pmic" compatible mediatek,mt6359
read -r -a pmic_irq <<< "$(fdtget -tx "$dtb" "$pmic" interrupts)"
fdtput -tx "$dtb" "$pmic" interrupts "${pmic_irq[@]:0:2}"
fdtput -tx "$dtb" "$pmic" '#address-cells' 0
vemc_old="$pmic/mt6359regulator/ldo_vemc"
vemc="$pmic/regulators/ldo_vemc_1"
fdtput -c "$dtb" "$pmic/regulators" "$vemc"
vemc_phandle=$(fdtget -tx "$dtb" "$vemc_old" phandle)
test "$(fdtget -tx "$dtb" "$emmc" vmmc-supply)" = "$vemc_phandle"
fdtput -ts "$dtb" "$vemc" regulator-name "$(fdtget -ts "$dtb" "$vemc_old" regulator-name)"
for prop in regulator-min-microvolt regulator-max-microvolt regulator-enable-ramp-delay phandle; do
    fdtput -tx "$dtb" "$vemc" "$prop" "$(fdtget -tx "$dtb" "$vemc_old" "$prop")"
done
fdtput -r "$dtb" "$vemc_old"
if fdtget -ts "$dtb" /__symbols__ mt_pmic_vemc_ldo_reg >/dev/null 2>&1; then
    fdtput -ts "$dtb" /__symbols__ mt_pmic_vemc_ldo_reg "$vemc"
fi

spmi=/spmi@10027000
test "$(fdtget -ts "$dtb" "$spmi" compatible)" = mediatek,mt6877-pmif-m
test "$(fdtget -ts "$dtb" "$spmi" reg-names)" = 'pmif pmifmpu spmimst'
read -r -a reg <<< "$(fdtget -tx "$dtb" "$spmi" reg)"
test "${#reg[@]}" = 12
fdtput -ts "$dtb" "$spmi" compatible mediatek,mt6877-pmif
fdtput -tx "$dtb" "$spmi" reg "${reg[@]:0:4}" "${reg[@]:8:4}"
fdtput -ts "$dtb" "$spmi" reg-names pmif spmimst
read -r -a clk <<< "$(fdtget -tx "$dtb" "$spmi" clocks)"
test "${#clk[@]}" = 16
fdtput -tx "$dtb" "$spmi" clocks "${clk[@]:0:4}" "${clk[@]:10:2}"
fdtput -ts "$dtb" "$spmi" clock-names pmif_sys_ck pmif_tmr_ck spmimst_clk_mux
fdtput -d "$dtb" "$spmi" interrupts interrupt-names irq_event_en swinf_ch_start ap_swinf_no grpid

# Change the endpoint and rail bindings while preserving the stock disabled state.
for sid in 3 6; do
    endpoint="$spmi/mt6315@$sid"
    legacy="$endpoint/mt6315_${sid}_regulator"
    target="$endpoint/regulators"
    test "$(fdtget -ts "$dtb" "$endpoint" status)" = disabled
    fdtput -ts "$dtb" "$endpoint" compatible mediatek,mt6315-regulator
    fdtput -tx "$dtb" "$endpoint" reg "$sid" 0
    fdtput -d "$dtb" "$endpoint" '#address-cells' '#size-cells'
    fdtput -c "$dtb" "$target"
    if fdtget -ts "$dtb" /__symbols__ "mt6315_${sid}_regulator" >/dev/null 2>&1; then
        fdtput -d "$dtb" /__symbols__ "mt6315_${sid}_regulator"
    fi
    for rail in $(fdtget -l "$dtb" "$legacy"); do
        name=${rail#"${sid}_"}
        fdtput -c "$dtb" "$target/$name"
        fdtput -ts "$dtb" "$target/$name" regulator-name \
            "$(fdtget -ts "$dtb" "$legacy/$rail" regulator-name)"
        for prop in regulator-min-microvolt regulator-max-microvolt regulator-enable-ramp-delay phandle; do
            fdtput -tx "$dtb" "$target/$name" "$prop" "$(fdtget -tx "$dtb" "$legacy/$rail" "$prop")"
        done
        if fdtget -ts "$dtb" /__symbols__ "mt6315_${sid}_$name" >/dev/null 2>&1; then
            fdtput -ts "$dtb" /__symbols__ "mt6315_${sid}_$name" "$target/$name"
        fi
    done
    fdtput -r "$dtb" "$legacy"
done

mv -- "$dtb" "$output_dtb"
