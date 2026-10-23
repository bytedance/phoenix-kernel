#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2022 Pico Immersive Pte. Ltd.

set -euo pipefail

BUILD_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST_DIR="$BUILD_DIR"

usage()
{
	cat <<EOF
Usage: $0 [--directory DIR]

Download and extract the required AOSP toolchains into DIR.
Both archives and extracted directories are kept in DIR.
The default DIR is:
  $BUILD_DIR
EOF
}

die()
{
	echo "error: $*" >&2
	exit 1
}

while [[ $# -gt 0 ]]; do
	case "$1" in
	-d | --directory)
		[[ $# -ge 2 ]] || die "$1 requires a directory"
		DEST_DIR="$2"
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

for command in awk curl sha256sum tar mktemp; do
	command -v "$command" >/dev/null ||
		die "required command not found: $command"
done

mkdir -p "$DEST_DIR"
DEST_DIR="$(cd "$DEST_DIR" && pwd)"

tmp_dir=""
cleanup()
{
	[[ -z "$tmp_dir" ]] || rm -rf "$tmp_dir"
}
trap cleanup EXIT

verify_archive()
{
	local archive="$1"
	local metadata_sha256="$2"
	local content_sha256="$3"
	local actual_metadata_sha256
	local actual_content_sha256

	actual_metadata_sha256="$(
		tar -tvzf "$archive" |
			awk '{
				printf "%s %s %s", $1, $2, $3
				for (i = 6; i <= NF; i++)
					printf " %s", $i
				print ""
			}' |
			sha256sum |
			awk '{print $1}'
	)" || return 1
	[[ "$actual_metadata_sha256" == "$metadata_sha256" ]] || return 1

	actual_content_sha256="$(
		tar -xOzf "$archive" |
			sha256sum |
			awk '{print $1}'
	)" || return 1
	[[ "$actual_content_sha256" == "$content_sha256" ]]
}

install_toolchain()
{
	local name="$1"
	local url="$2"
	local metadata_sha256="$3"
	local content_sha256="$4"
	local expected_executable="$5"
	local archive="$DEST_DIR/$name.tar.gz"
	local destination="$DEST_DIR/$name"
	local marker="$destination/.archive.sha256"
	local payload_id="$metadata_sha256:$content_sha256"

	if [[ -x "$destination/$expected_executable" ]] &&
		[[ -f "$marker" ]] &&
		[[ "$(<"$marker")" == "$payload_id" ]]; then
		echo "==> Reuse $destination"
		return
	fi

	[[ ! -e "$destination" ]] ||
		die "existing directory does not match the required archive: $destination"

	if [[ -f "$archive" ]] &&
		verify_archive "$archive" "$metadata_sha256" "$content_sha256"; then
		echo "==> Reuse verified archive $archive"
	else
		rm -f "$archive"
		echo "==> Download $name"
		curl --fail --location --retry 4 --retry-delay 2 \
			--output "$archive" "$url"
		verify_archive "$archive" "$metadata_sha256" "$content_sha256" ||
			die "archive payload verification failed: $archive"
	fi

	tmp_dir="$(mktemp -d "$DEST_DIR/.${name}.XXXXXX")"
	tar -xzf "$archive" -C "$tmp_dir"
	[[ -x "$tmp_dir/$expected_executable" ]] ||
		die "archive does not contain $expected_executable: $archive"
	printf '%s\n' "$payload_id" > "$tmp_dir/.archive.sha256"
	mv "$tmp_dir" "$destination"
	tmp_dir=""
	echo "==> Installed $destination"
}

install_toolchain \
	clang-r365631c \
	https://android.googlesource.com/platform/prebuilts/clang/host/linux-x86/+archive/4d3731f193390a521b189113ee03ce725e043379/clang-r365631c.tar.gz \
	f2ec2b303f6e4896243df129d45de7bbc64f165409ece9c269eee6c23dffbfd7 \
	1809d1deda066caf97eb53f18fa1270ba76f1740662c2fabbf0a9d2f3a656b37 \
	bin/clang

install_toolchain \
	aarch64-linux-android-4.9 \
	https://android.googlesource.com/platform/prebuilts/gcc/linux-x86/aarch64/aarch64-linux-android-4.9/+archive/f5be2190d5f8250ba248ab812ded4813f6196c1e.tar.gz \
	c8a59ee560bf32dc45dda73898a8c511ba232a2e8e2ce06bc071b9ae6da46773 \
	107a3f11710aefa35726188024c2cee544d074590af26409e89360e1e15de64c \
	bin/aarch64-linux-android-gcc

install_toolchain \
	arm-linux-androideabi-4.9 \
	https://android.googlesource.com/platform/prebuilts/gcc/linux-x86/arm/arm-linux-androideabi-4.9/+archive/28ef1de19e00b15177089cc59818aa7fcc582f2e.tar.gz \
	c1f86de0c468a36ac7704a9bc8aa7024a3e80627f2907c63092a2e9c94ff4484 \
	fe48bc42b066d6d31761949963f01af0a87b75efee83634c0c97685e96bbad30 \
	bin/arm-linux-androideabi-gcc

echo "Toolchains are ready in: $DEST_DIR"
