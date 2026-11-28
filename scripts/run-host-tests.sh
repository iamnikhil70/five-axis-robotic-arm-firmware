#!/usr/bin/env sh
set -eu
mkdir -p .build
${CXX:-c++} -std=c++17 -Wall -Wextra -Wpedantic -Werror \
  -Icommon/include -Ifirmware/include tests/test_main.cpp \
  -o .build/phase1_tests
.build/phase1_tests

