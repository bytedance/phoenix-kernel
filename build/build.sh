#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2022 Pico Immersive Pte. Ltd.

set -euo pipefail

BUILD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$BUILD_DIR/.." && pwd)"

TOOLCHAINS="${TOOLCHAINS:-$BUILD_DIR}"
KERNEL_OUT="${KERNEL_OUT:-${OUT_DIR:-$ROOT/out}}"
DIST_DIR="${DIST_DIR:-}"
JOBS="${JOBS:-$(nproc)}"
DEFCONFIG="${DEFCONFIG:-vendor/kona-perf_defconfig}"
KERNEL_HOSTCFLAGS="${KERNEL_HOSTCFLAGS:--fcommon}"
WLAN_CHIPS="${WLAN_CHIPS:-qca6490 qca6390}"

usage()
{
	cat <<EOF
Usage: $0 [options]

Options:
  --toolchains DIR  Toolchain directory (default: $BUILD_DIR)
  --out DIR         Kernel output directory (default: $ROOT/out)
  --jobs N          Parallel build jobs (default: nproc)
  --help            Show this help

Environment overrides remain available:
  TOOLCHAINS CLANG CROSS_COMPILE CROSS_COMPILE_COMPAT
  KERNEL_OUT OUT_DIR DIST_DIR JOBS DEFCONFIG KERNEL_HOSTCFLAGS WLAN_CHIPS

When an option and its environment variable are both omitted:
  toolchains      $BUILD_DIR
  kernel output   $ROOT/out
  distribution   <kernel output>/dist
  jobs            nproc
  defconfig       vendor/kona-perf_defconfig
  WLAN chips      qca6490 qca6390
EOF
}

die()
{
	echo "error: $*" >&2
	exit 1
}

while [[ $# -gt 0 ]]; do
	case "$1" in
	--toolchains)
		[[ $# -ge 2 ]] || die "$1 requires a directory"
		TOOLCHAINS="$2"
		shift 2
		;;
	--out)
		[[ $# -ge 2 ]] || die "$1 requires a directory"
		KERNEL_OUT="$2"
		shift 2
		;;
	--jobs)
		[[ $# -ge 2 ]] || die "$1 requires a number"
		JOBS="$2"
		shift 2
		;;
	-h | --help)
		usage
		exit 0
		;;
	*)
		die "unknown argument: $1"
		;;
	esac
done

[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || die "--jobs must be a positive integer"

DIST_DIR="${DIST_DIR:-$KERNEL_OUT/dist}"
CLANG="${CLANG:-$TOOLCHAINS/clang-r365631c/bin/clang}"
CROSS_COMPILE="${CROSS_COMPILE:-$TOOLCHAINS/aarch64-linux-android-4.9/bin/aarch64-linux-android-}"
CROSS_COMPILE_COMPAT="${CROSS_COMPILE_COMPAT:-$TOOLCHAINS/arm-linux-androideabi-4.9/bin/arm-linux-androideabi-}"

[[ -f "$ROOT/arch/arm64/configs/$DEFCONFIG" ]] ||
	die "defconfig not found: arch/arm64/configs/$DEFCONFIG"
[[ -f "$ROOT/config/ProductConfig.h" ]] ||
	die "product configuration not found: config/ProductConfig.h"
[[ -x "$CLANG" ]] || die "clang not found: $CLANG"
[[ -x "${CROSS_COMPILE}gcc" ]] ||
	die "AArch64 cross compiler not found: ${CROSS_COMPILE}gcc"
[[ -x "${CROSS_COMPILE_COMPAT}gcc" ]] ||
	die "ARM cross compiler not found: ${CROSS_COMPILE_COMPAT}gcc"
command -v python2 >/dev/null ||
	die "python2 is required by scripts/gcc-wrapper.py"

export PATH
PATH="$(dirname "$CLANG"):$(dirname "${CROSS_COMPILE}gcc"):$(dirname "${CROSS_COMPILE_COMPAT}gcc"):$PATH"

kernel_make_args=(
	-C "$ROOT"
	O="$KERNEL_OUT"
	ARCH=arm64
	CROSS_COMPILE="$CROSS_COMPILE"
	CROSS_COMPILE_COMPAT="$CROSS_COMPILE_COMPAT"
	REAL_CC="$CLANG"
	CLANG_TRIPLE=aarch64-linux-gnu-
	PYTHON=python2
	HOSTCFLAGS="$KERNEL_HOSTCFLAGS"
)

kernel_modules=(
	drivers/char/rdbg.ko
	drivers/media/platform/msm/broadcast/tspp.ko
	drivers/media/platform/msm/dvb/adapter/mpq-adapter.ko
	drivers/media/platform/msm/dvb/demux/mpq-dmx-hw-plugin.ko
	drivers/media/usb/gspca/gspca_main.ko
	drivers/misc/wigig_sensing.ko
	drivers/net/wireless/ath/wil6210/wil6210.ko
	drivers/platform/msm/msm_11ad/msm_11ad_proxy.ko
	drivers/soc/qcom/llcc_perfmon.ko
	drivers/video/backlight/lcd.ko
	net/bridge/br_netfilter.ko
)

build_kernel()
{
	local module

	mkdir -p "$KERNEL_OUT"
	echo "==> Configure $DEFCONFIG"
	make "${kernel_make_args[@]}" "$DEFCONFIG"

	echo "==> Build kernel, modules and device trees"
	make "${kernel_make_args[@]}" -j"$JOBS" Image modules dtbs

	[[ -f "$KERNEL_OUT/arch/arm64/boot/Image" ]] ||
		die "kernel Image was not built"
	[[ -f "$KERNEL_OUT/vmlinux" ]] || die "vmlinux was not built"

	rm -rf "$DIST_DIR/kernel"
	mkdir -p "$DIST_DIR/kernel"
	for module in "${kernel_modules[@]}"; do
		[[ -f "$KERNEL_OUT/$module" ]] ||
			die "expected kernel module was not built: $module"
		cp -f "$KERNEL_OUT/$module" "$DIST_DIR/kernel/"
	done
}

SOURCE_AUDIO_ROOT="$ROOT/audio-kernel"
AUDIO_ROOT="$KERNEL_OUT/dlkm/audio-root"
AUDIO_PRODUCT_OUT="$KERNEL_OUT/dlkm/audio"
AUDIO_SYMVERS_ROOT="$AUDIO_PRODUCT_OUT/obj/vendor/qcom/opensource/audio-kernel"
AUDIO_MODULES_OUT="$DIST_DIR/audio"

audio_dirs=(
	ipc
	dsp
	dsp/codecs
	soc
	asoc/codecs
	asoc
	asoc/codecs/bolero
	asoc/codecs/wcd938x
)

declare -A audio_modnames=(
	[ipc]=apr_dlkm
	[dsp]=q6_dlkm
	[dsp/codecs]=native_dlkm
	[soc]=soc_dlkm
	[asoc/codecs]=wcd_core_dlkm
	[asoc]=platform_dlkm
	[asoc/codecs/bolero]=bolero_cdc_dlkm
	[asoc/codecs/wcd938x]=wcd938x_dlkm
)

audio_make_args=(
	-C "$ROOT"
	O="$KERNEL_OUT"
	ARCH=arm64
	CROSS_COMPILE="$CROSS_COMPILE"
	CROSS_COMPILE_COMPAT="$CROSS_COMPILE_COMPAT"
	REAL_CC="$CLANG"
	CLANG_TRIPLE=aarch64-linux-gnu-
	KCFLAGS="-I$AUDIO_ROOT/soc"
	AUDIO_ROOT="$AUDIO_ROOT"
	OUT="$AUDIO_PRODUCT_OUT"
	BOARD_PLATFORM=kona
	CONFIG_ARCH_KONA=y
	CONFIG_SND_SOC_KONA=m
)

prepare_audio_outputs()
{
	local node
	local dir

	rm -rf "$KERNEL_OUT/audio-kernel" "$AUDIO_ROOT" \
		"$AUDIO_PRODUCT_OUT" "$AUDIO_MODULES_OUT"
	mkdir -p "$AUDIO_MODULES_OUT"

	mkdir -p "$AUDIO_ROOT/include/soc" "$AUDIO_ROOT/soc"
	for node in "$SOURCE_AUDIO_ROOT"/*; do
		case "${node##*/}" in
		include | soc) continue ;;
		esac
		ln -s "$node" "$AUDIO_ROOT/${node##*/}"
	done
	for node in "$SOURCE_AUDIO_ROOT/include"/*; do
		[[ "${node##*/}" == soc ]] && continue
		ln -s "$node" "$AUDIO_ROOT/include/${node##*/}"
	done
	for node in "$SOURCE_AUDIO_ROOT/include/soc"/*; do
		[[ "${node##*/}" == internal.h ]] && continue
		ln -s "$node" "$AUDIO_ROOT/include/soc/${node##*/}"
	done
	for node in "$SOURCE_AUDIO_ROOT/soc"/*; do
		case "${node##*/}" in
		core.h | pinctrl-utils.h) continue ;;
		esac
		ln -s "$node" "$AUDIO_ROOT/soc/${node##*/}"
	done
	ln -s "$ROOT/drivers/pinctrl/core.h" "$AUDIO_ROOT/soc/core.h"
	ln -s "$ROOT/drivers/pinctrl/pinctrl-utils.h" \
		"$AUDIO_ROOT/soc/pinctrl-utils.h"
	ln -s "$ROOT/drivers/base/regmap/internal.h" \
		"$AUDIO_ROOT/include/soc/internal.h"

	for dir in "${audio_dirs[@]}" asoc/codecs/wcd934x asoc/codecs/wcd937x; do
		mkdir -p "$AUDIO_SYMVERS_ROOT/$dir"
		: > "$AUDIO_SYMVERS_ROOT/$dir/Module.symvers"
	done
	for dir in "${audio_dirs[@]}"; do
		mkdir -p "$KERNEL_OUT/audio-kernel/$dir"
		cp -f "$SOURCE_AUDIO_ROOT/$dir/Kbuild" \
			"$KERNEL_OUT/audio-kernel/$dir/Kbuild"
	done
}

build_audio_dir()
{
	local dir="$1"
	local modpost_warn="$2"
	local dependency
	local extra_symvers=""
	local -a extra=()

	if [[ "$modpost_warn" == 1 ]]; then
		extra+=(KBUILD_MODPOST_WARN=1)
	else
		for dependency in "${audio_dirs[@]}"; do
			[[ "$dependency" == "$dir" ]] && continue
			extra_symvers+="$AUDIO_SYMVERS_ROOT/$dependency/Module.symvers "
		done
		extra+=(KBUILD_EXTRA_SYMBOLS="${extra_symvers% }")
	fi

	echo "==> Audio $dir"
	make "${audio_make_args[@]}" \
		M="audio-kernel/$dir" \
		MODNAME="${audio_modnames[$dir]}" \
		"${extra[@]}" \
		-j"$JOBS" modules
	cp -f "$KERNEL_OUT/audio-kernel/$dir/Module.symvers" \
		"$AUDIO_SYMVERS_ROOT/$dir/Module.symvers"
}

copy_audio_module()
{
	local dir="$1"
	local built_name="$2"
	local installed_name="$3"
	local source="$KERNEL_OUT/audio-kernel/$dir/$built_name"

	[[ -f "$source" ]] || die "expected audio module was not built: $source"
	cp -f "$source" "$AUDIO_MODULES_OUT/$installed_name"
}

build_audio()
{
	local dir

	prepare_audio_outputs
	for dir in "${audio_dirs[@]}"; do
		build_audio_dir "$dir" 1
	done
	for dir in "${audio_dirs[@]}"; do
		build_audio_dir "$dir" 0
	done

	copy_audio_module ipc apr_dlkm.ko audio_apr.ko
	copy_audio_module dsp q6_dlkm.ko audio_q6.ko
	copy_audio_module dsp adsp_loader_dlkm.ko audio_adsp_loader.ko
	copy_audio_module dsp q6_notifier_dlkm.ko audio_q6_notifier.ko
	copy_audio_module dsp usf_dlkm.ko audio_usf.ko
	copy_audio_module dsp q6_pdr_dlkm.ko audio_q6_pdr.ko
	copy_audio_module dsp/codecs native_dlkm.ko audio_native.ko
	copy_audio_module soc pinctrl_lpi_dlkm.ko audio_pinctrl_lpi.ko
	copy_audio_module soc pinctrl_wcd_dlkm.ko audio_pinctrl_wcd.ko
	copy_audio_module soc swr_dlkm.ko audio_swr.ko
	copy_audio_module soc swr_ctrl_dlkm.ko audio_swr_ctrl.ko
	copy_audio_module soc snd_event_dlkm.ko audio_snd_event.ko
	copy_audio_module asoc platform_dlkm.ko audio_platform.ko
	copy_audio_module asoc machine_dlkm.ko audio_machine_kona.ko
	copy_audio_module asoc/codecs wcd_core_dlkm.ko audio_wcd_core.ko
	copy_audio_module asoc/codecs wcd9xxx_dlkm.ko audio_wcd9xxx.ko
	copy_audio_module asoc/codecs wsa881x_dlkm.ko audio_wsa881x.ko
	copy_audio_module asoc/codecs mbhc_dlkm.ko audio_mbhc.ko
	copy_audio_module asoc/codecs stub_dlkm.ko audio_stub.ko
	copy_audio_module asoc/codecs hdmi_dlkm.ko audio_hdmi.ko
	copy_audio_module asoc/codecs/bolero bolero_cdc_dlkm.ko audio_bolero_cdc.ko
	copy_audio_module asoc/codecs/bolero wsa_macro_dlkm.ko audio_wsa_macro.ko
	copy_audio_module asoc/codecs/bolero va_macro_dlkm.ko audio_va_macro.ko
	copy_audio_module asoc/codecs/bolero tx_macro_dlkm.ko audio_tx_macro.ko
	copy_audio_module asoc/codecs/bolero rx_macro_dlkm.ko audio_rx_macro.ko
	copy_audio_module asoc/codecs/wcd938x wcd938x_dlkm.ko audio_wcd938x.ko
	copy_audio_module asoc/codecs/wcd938x wcd938x_slave_dlkm.ko audio_wcd938x_slave.ko
}

build_wlan()
{
	local wlan_root="$ROOT/wlan/qcacld-3.0"
	local wlan_common_inc="$ROOT/wlan/qca-wifi-host-cmn"
	local wlan_fw_api="$ROOT/wlan/fw-api"
	local modules_out="$DIST_DIR/wlan"
	local chip
	local module
	local -a chip_options
	local -a make_args=(
		-C "$ROOT"
		O="$KERNEL_OUT"
		ARCH=arm64
		CROSS_COMPILE="$CROSS_COMPILE"
		CROSS_COMPILE_COMPAT="$CROSS_COMPILE_COMPAT"
		REAL_CC="$CLANG"
		CLANG_TRIPLE=aarch64-linux-gnu-
		M=wlan/qcacld-3.0
		WLAN_ROOT="$wlan_root"
		WLAN_COMMON_ROOT=../qca-wifi-host-cmn
		WLAN_COMMON_INC="$wlan_common_inc"
		WLAN_FW_API="$wlan_fw_api"
		WLAN_PROFILE=default
		BOARD_PLATFORM=kona
		CONFIG_QCA_CLD_WLAN=m
		MODNAME=wlan
	)

	[[ -f "$wlan_root/Kbuild" ]] || die "qcacld source not found"
	[[ -d "$wlan_common_inc/qdf" ]] || die "qca-wifi-host-cmn source not found"
	[[ -d "$wlan_fw_api/fw" ]] || die "WLAN fw-api source not found"

	rm -rf "$modules_out"
	mkdir -p "$modules_out"
	for chip in $WLAN_CHIPS; do
		case "$chip" in
		qca6390)
			chip_options=(CONFIG_CNSS_QCA6390=y)
			;;
		qca6490)
			chip_options=(
				CONFIG_CNSS_QCA6490=y
				CONFIG_WLAN_SYNC_TSF_PLUS=y
				CONFIG_WLAN_SYNC_TSF_TIMER=y
				CONFIG_WLAN_TWT_SAP_STA_COUNT=2
				CONFIG_WLAN_TWT_SAP_PDEV_COUNT=y
			)
			;;
		*)
			die "unsupported Kona WLAN chip: $chip"
			;;
		esac

		rm -rf "$KERNEL_OUT/wlan/qcacld-3.0" \
			"$KERNEL_OUT/wlan/qca-wifi-host-cmn"
		mkdir -p "$KERNEL_OUT/wlan/qcacld-3.0"
		cp -f "$wlan_root/Kbuild" "$KERNEL_OUT/wlan/qcacld-3.0/Kbuild"

		echo "==> WLAN $chip"
		make "${make_args[@]}" \
			DEVNAME="$chip" \
			DYNAMIC_SINGLE_CHIP="$chip" \
			"${chip_options[@]}" \
			-j"$JOBS" modules

		module="$KERNEL_OUT/wlan/qcacld-3.0/wlan.ko"
		[[ -f "$module" ]] || die "WLAN module was not built: $chip"
		cp -f "$module" "$modules_out/qca_cld3_${chip}.ko"
	done
}

build_rmnet_module()
{
	local name="$1"
	local rmnet_root="$ROOT/data-kernel/drivers/rmnet"
	local dir="data-kernel/drivers/rmnet/$name"
	local module="rmnet_$name.ko"
	local modules_out="$DIST_DIR/rmnet"
	local -a options=()

	case "$name" in
	perf)
		options=(RMNET_PERF=m)
		;;
	shs)
		options=(
			RMNET_SHS_ROOT="$rmnet_root/shs"
			MODNAME=rmnet_shs
		)
		;;
	*)
		die "unsupported RMNET module: $name"
		;;
	esac

	rm -rf "$KERNEL_OUT/$dir"
	mkdir -p "$KERNEL_OUT/$dir"
	cp -f "$ROOT/$dir/Kbuild" "$KERNEL_OUT/$dir/Kbuild"

	echo "==> $module"
	make "${kernel_make_args[@]}" \
		M="$dir" \
		"${options[@]}" \
		-j"$JOBS" modules

	[[ -f "$KERNEL_OUT/$dir/$module" ]] ||
		die "expected RMNET module was not built: $module"
	cp -f "$KERNEL_OUT/$dir/$module" "$modules_out/$module"
}

build_rmnet()
{
	[[ -f "$ROOT/data-kernel/drivers/rmnet/perf/Kbuild" ]] ||
		die "rmnet_perf source not found"
	[[ -f "$ROOT/data-kernel/drivers/rmnet/shs/Kbuild" ]] ||
		die "rmnet_shs source not found"
	rm -rf "$DIST_DIR/rmnet"
	mkdir -p "$DIST_DIR/rmnet"
	build_rmnet_module perf
	build_rmnet_module shs
}

rm -rf "$DIST_DIR"
mkdir -p "$DIST_DIR"

build_kernel
build_audio
build_wlan
build_rmnet

echo
echo "Build complete"
echo "Kernel output: $KERNEL_OUT"
echo "Distribution: $DIST_DIR"
find "$DIST_DIR" -type f -name '*.ko' -printf '%P\n' | sort
