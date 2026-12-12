#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$(mktemp -d "${TMPDIR:-/tmp}/comp_arch_hw1_tests.XXXXXX")"
trap 'rm -rf "$BUILD_DIR"' EXIT

CXX="${CXX:-g++}"

"$CXX" -std=c++11 -Wall -Wextra -pedantic \
    -I"$ROOT_DIR" \
    "$ROOT_DIR/tests/test_predictor.cpp" \
    "$ROOT_DIR/bp.cpp" \
    -o "$BUILD_DIR/test_predictor"

"$BUILD_DIR/test_predictor"
