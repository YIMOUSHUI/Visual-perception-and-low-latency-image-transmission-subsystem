#!/usr/bin/env bash
set -euo pipefail

readonly state_file=/tmp/p4a_tune.state
readonly big_policy=/sys/devices/system/cpu/cpufreq/policy4
readonly governor_file=$big_policy/scaling_governor
readonly min_freq_file=$big_policy/scaling_min_freq
readonly max_freq_file=$big_policy/scaling_max_freq
readonly default_big_freq=1608000
readonly wmem_key=net.core.wmem_max
readonly target_cpu=7
readonly target_wmem=4194304
readonly cpu_list_pattern='^[0-9]+(-[0-9]+)?(,[0-9]+(-[0-9]+)?)*$'

warn() { printf '[P4-A] WARN %s\n' "$*" >&2; }
die() { warn "$*"; exit 1; }

read_value() {
    local value
    if [[ -r "$1" ]] && IFS= read -r value < "$1"; then
        printf '%s' "$value"
    else
        printf 'unavailable'
    fi
}

discover_irqs() {
    # Identify the RK3576 lines from the P4-A activity snapshot by controller
    # hwirq and exact handler name. Linux IRQ numbers are resolved at runtime.
    awk '
        BEGIN {
            owner[279] = "27700000.npu"
            owner[360] = "rga2"
            owner[325] = "eth0"
            owner[350] = "rkcifhw"
            owner[355] = "rkisp_hw"
            owner[354] = "rkisp_hw"
            owner[342] = "27a00000.rkvenc-core"
        }
        NR == 1 { cpus = NF; next }
        $1 ~ /^[0-9]+:$/ && $(cpus + 2) == "GICv2" {
            hw = $(cpus + 3)
            if (!(hw in owner)) { next }
            for (i = cpus + 5; i <= NF; ++i) {
                name = $i
                sub(/,$/, "", name)
                if (name == owner[hw]) {
                    sub(/:$/, "", $1)
                    print $1, hw, name
                    break
                }
            }
        }
    ' /proc/interrupts
}

irq_status() {
    local irq=$1 hw=$2 device=$3
    printf '[P4-A] IRQ %s hwirq=%s %-22s requested=%s effective=%s\n' \
        "$irq" "$hw" "$device" \
        "$(read_value "/proc/irq/$irq/smp_affinity_list")" \
        "$(read_value "/proc/irq/$irq/effective_affinity_list")"
}

policy_status() {
    printf '[P4-A] policy4 governor=%s min_kHz=%s current_kHz=%s max_kHz=%s\n' \
        "$(read_value "$governor_file")" "$(read_value "$min_freq_file")" \
        "$(read_value "$big_policy/scaling_cur_freq")" "$(read_value "$max_freq_file")"
}

show_status() {
    local irq hw device cpu idle zone temperature
    if [[ -e "$state_file" || -L "$state_file" ]]; then
        printf '[P4-A] Baseline snapshot present at %s\n' "$state_file"
    else
        printf '[P4-A] Baseline snapshot absent\n'
    fi
    for irq in "${irq_order[@]}"; do
        read -r hw device <<< "${live_irqs[$irq]}"
        irq_status "$irq" "$hw" "$device"
    done
    policy_status
    printf '[P4-A] kernel.sched_util_clamp_min_rt_default=%s\n' \
        "$(sysctl -n kernel.sched_util_clamp_min_rt_default 2>/dev/null || printf 'unavailable')"
    for zone in /sys/class/thermal/thermal_zone*; do
        [[ -d "$zone" ]] || continue
        temperature=$(read_value "$zone/temp")
        if [[ "$temperature" =~ ^-?[0-9]+$ ]]; then
            temperature=$(LC_ALL=C awk -v milli="$temperature" 'BEGIN { printf "%.1f", milli / 1000 }')
        else
            temperature=unavailable
        fi
        printf '[P4-A] %s type=%s temp_C=%s\n' \
            "${zone##*/}" "$(read_value "$zone/type")" "$temperature"
    done
    for cpu in {4..7}; do
        for idle in /sys/devices/system/cpu/cpu"$cpu"/cpuidle/state*; do
            [[ -d "$idle" ]] || continue
            printf '[P4-A] CPU%s %s name=%s latency_us=%s disabled=%s usage=%s\n' \
                "$cpu" "${idle##*/}" "$(read_value "$idle/name")" \
                "$(read_value "$idle/latency")" "$(read_value "$idle/disable")" \
                "$(read_value "$idle/usage")"
        done
    done
    if [[ -c /dev/cpu_dma_latency ]]; then
        printf '[P4-A] /dev/cpu_dma_latency present, check [VISION PM] for the request\n'
    else
        warn '/dev/cpu_dma_latency unavailable'
    fi
    printf '[P4-A] %s=%s\n' "$wmem_key" "$(sysctl -n "$wmem_key" 2>/dev/null || printf 'unavailable')"
}

valid_frequency_range() {
    local min=$1 max=$2
    [[ "$min" =~ ^[1-9][0-9]*$ && "$max" =~ ^[1-9][0-9]*$ ]] && (( min <= max ))
}

validate_big_frequency() {
    local requested=$1 available frequency
    local -a opps=()
    [[ "$requested" =~ ^[1-9][0-9]*$ ]] || die "Invalid --big-freq value: $requested"
    available=$(read_value "$big_policy/scaling_available_frequencies")
    [[ -n "$available" && "$available" != unavailable ]] || die 'Cannot read policy4 available frequencies'
    read -r -a opps <<< "$available"
    for frequency in "${opps[@]}"; do
        [[ "$frequency" != "$requested" ]] || return 0
    done
    die "policy4 does not support $requested kHz. Available kHz: $available"
}

save_baseline() {
    local governor min_freq max_freq wmem irq hw device affinity
    governor=$(read_value "$governor_file")
    min_freq=$(read_value "$min_freq_file")
    max_freq=$(read_value "$max_freq_file")
    wmem=$(sysctl -n "$wmem_key") || die "Cannot read $wmem_key"
    [[ "$governor" =~ ^[[:alnum:]_-]+$ && "$governor" != unavailable && "$wmem" =~ ^[0-9]+$ ]] ||
        die 'Cannot read the policy4 governor or wmem_max baseline'
    valid_frequency_range "$min_freq" "$max_freq" ||
        die 'Cannot read a valid policy4 frequency baseline'

    pending=$(mktemp -- "$state_file.XXXXXX") || die 'Cannot create baseline snapshot'
    trap 'rm -f -- "$pending"' EXIT
    {
        printf 'boot %s\ngovernor %s\nmin_freq %s\nmax_freq %s\nwmem %s\n' \
            "$boot_id" "$governor" "$min_freq" "$max_freq" "$wmem"
        for irq in "${irq_order[@]}"; do
            read -r hw device <<< "${live_irqs[$irq]}"
            affinity=$(read_value "/proc/irq/$irq/smp_affinity_list")
            if [[ "$affinity" =~ $cpu_list_pattern ]]; then
                printf 'irq %s %s %s %s\n' "$irq" "$hw" "$device" "$affinity"
            else
                warn "IRQ $irq has no readable affinity list, skipping"
            fi
        done
    } > "$pending"
    ln -T -- "$pending" "$state_file" || die "Cannot save baseline at $state_file"
    rm -f -- "$pending"
    trap - EXIT
    printf '[P4-A] Saved baseline in %s\n' "$state_file"
}

load_baseline() {
    local key value hw device affinity extra saved_boot=
    [[ -f "$state_file" && ! -L "$state_file" && -O "$state_file" &&
       "$(stat -c '%a' -- "$state_file")" == 600 ]] ||
        die "Expected a root-owned regular file with mode 600 at $state_file"

    while read -r key value hw device affinity extra; do
        case "$key" in
            boot) saved_boot=$value ;;
            governor) saved_governor=$value ;;
            min_freq) saved_min_freq=$value ;;
            max_freq) saved_max_freq=$value ;;
            wmem) saved_wmem=$value ;;
            irq)
                [[ "$value" =~ ^[0-9]+$ && "$hw" =~ ^[0-9]+$ &&
                   "$device" =~ ^[[:alnum:]._-]+$ &&
                   "$affinity" =~ $cpu_list_pattern && -z "$extra" ]] ||
                    die "Invalid IRQ entry in $state_file"
                saved_irqs+=("$value $hw $device $affinity")
                ;;
            *) die "Invalid baseline entry in $state_file" ;;
        esac
    done < "$state_file"
    [[ "$saved_boot" == "$boot_id" ]] || die "Saved baseline in $state_file belongs to a different boot"
    [[ "$saved_governor" =~ ^[[:alnum:]_-]+$ && "$saved_wmem" =~ ^[0-9]+$ ]] ||
        die "Incomplete governor or wmem baseline in $state_file"
    if [[ -z "$saved_min_freq" && -z "$saved_max_freq" ]]; then
        # The earlier script only changed the governor. Restore its saved
        # settings before applying any frequency limits with this version.
        [[ "$mode" == restore ]] ||
            die "Baseline in $state_file lacks frequency limits. Run restore before apply."
    else
        valid_frequency_range "$saved_min_freq" "$saved_max_freq" ||
            die "Invalid frequency limits in $state_file"
    fi
}

set_attribute() {
    local path=$1 requested=$2 current
    current=$(read_value "$path")
    [[ "$current" != "$requested" ]] || return 0
    if [[ ! -w "$path" ]] || ! printf '%s\n' "$requested" > "$path"; then
        warn "Cannot write $requested to $path"
        return 1
    fi
    current=$(read_value "$path")
    if [[ "$current" != "$requested" ]]; then
        warn "$path requested=$requested readback=$current"
        return 1
    fi
}

set_irqs() {
    local mode=$1 row irq hw device affinity failed=0
    for row in "${saved_irqs[@]}"; do
        read -r irq hw device affinity <<< "$row"
        if [[ "${live_irqs[$irq]:-}" != "$hw $device" ]]; then
            warn "IRQ $irq no longer matches hwirq=$hw handler=$device, skipping"
            failed=1
            continue
        fi
        if [[ "$mode" == apply ]]; then affinity=$target_cpu; fi
        set_attribute "/proc/irq/$irq/smp_affinity_list" "$affinity" || failed=1
        irq_status "$irq" "$hw" "$device"
        if [[ "$mode" == apply && "$(read_value "/proc/irq/$irq/effective_affinity_list")" != "$target_cpu" ]]; then
            warn "IRQ $irq is not effective on CPU$target_cpu"
            failed=1
        fi
    done
    return "$failed"
}

set_frequency_limits() {
    local requested_min=$1 requested_max=$2 current_min current_max
    current_min=$(read_value "$min_freq_file")
    current_max=$(read_value "$max_freq_file")
    if ! valid_frequency_range "$current_min" "$current_max"; then
        warn "Cannot read valid policy4 limits. min=$current_min max=$current_max"
        return 1
    fi

    # Raise the ceiling first if the new floor exceeds it. Otherwise the
    # new floor can be set first, including when lowering the ceiling.
    if (( requested_min > current_max )); then
        set_attribute "$max_freq_file" "$requested_max" &&
            set_attribute "$min_freq_file" "$requested_min"
    else
        set_attribute "$min_freq_file" "$requested_min" &&
            set_attribute "$max_freq_file" "$requested_max"
    fi
}

set_policy() {
    local governor=$1 wmem=$2 min_freq=$3 max_freq=$4 failed=0 current
    if set_attribute "$governor_file" "$governor"; then
        if [[ -n "$min_freq" ]]; then
            set_frequency_limits "$min_freq" "$max_freq" || failed=1
        fi
    else
        failed=1
    fi
    policy_status

    current=$(sysctl -n "$wmem_key") || current=unavailable
    if [[ "$current" != "$wmem" ]]; then
        sysctl -qw "$wmem_key=$wmem" || failed=1
        current=$(sysctl -n "$wmem_key") || current=unavailable
        if [[ "$current" != "$wmem" ]]; then
            warn "$wmem_key requested=$wmem readback=$current"
            failed=1
        fi
    fi
    printf '[P4-A] %s=%s\n' "$wmem_key" "$current"
    return "$failed"
}

usage() {
    printf 'Usage: sudo bash %s apply [--big-freq <kHz>] | restore | status\n' "$0" >&2
    exit 2
}

mode=${1:-}
big_freq=$default_big_freq
case "$mode" in
    apply)
        if [[ $# == 3 && $2 == --big-freq ]]; then
            big_freq=$3
        elif [[ $# != 1 ]]; then
            usage
        fi
        ;;
    restore|status) [[ $# == 1 ]] || usage ;;
    *) usage ;;
esac
[[ $EUID == 0 ]] || die "Root required. Run: sudo bash $0 $mode"

if [[ "$mode" == apply ]]; then
    validate_big_frequency "$big_freq"
fi
if [[ "$mode" != status ]]; then
    umask 077
    exec 9> /run/vision-p4a-tune.lock
    flock -x 9
fi

declare -A live_irqs=()
irq_order=()
found=$(discover_irqs) || die 'Cannot read /proc/interrupts'
while read -r irq hw device; do
    [[ -n "$irq" ]] || continue
    live_irqs[$irq]="$hw $device"
    irq_order+=("$irq")
done <<< "$found"
if [[ ${#live_irqs[@]} -ne 7 ]]; then
    warn "Found ${#live_irqs[@]} of 7 documented RK3576 IRQ lines"
fi
if systemctl is-active --quiet irqbalance.service 2>/dev/null || pgrep -x irqbalance >/dev/null 2>&1; then
    warn 'irqbalance is running and may override the requested IRQ affinities'
fi
if [[ "$mode" == status ]]; then
    show_status
    exit 0
fi

boot_id=$(read_value /proc/sys/kernel/random/boot_id)
[[ "$boot_id" != unavailable ]] || die 'Cannot read current boot ID'
if [[ ! -e "$state_file" && ! -L "$state_file" ]]; then
    if [[ "$mode" == restore ]]; then
        printf '[P4-A] No baseline to restore\n'
        exit 0
    fi
    save_baseline
fi

saved_governor=
saved_min_freq=
saved_max_freq=
saved_wmem=
saved_irqs=()
load_baseline
failed=0
if [[ "$mode" == apply ]]; then
    if [[ ${#saved_irqs[@]} -ne 7 ]]; then failed=1; fi
    set_irqs apply || failed=1
    set_policy performance "$target_wmem" "$big_freq" "$big_freq" || failed=1
else
    set_irqs restore || failed=1
    set_policy "$saved_governor" "$saved_wmem" "$saved_min_freq" "$saved_max_freq" || failed=1
    if [[ "$failed" == 0 ]]; then
        rm -- "$state_file"
        printf '[P4-A] Restored baseline and removed %s\n' "$state_file"
    fi
fi
if [[ "$failed" != 0 ]]; then
    warn "Some settings were unavailable or did not take effect. Baseline kept at $state_file"
fi
exit "$failed"
