#!/bin/bash
# Host unit test execution wrapper for Submersible Control Unit
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "=== Compiling Host SystemTaskManager Test Suite ==="
g++ -std=c++20 -Wall -Wextra -O2 -I../main test_system_task_manager.cpp ../main/utils/SystemTaskManager.cc -o test_system_task_manager

echo "=== Executing Host SystemTaskManager Test Suite ==="
./test_system_task_manager
rm -f test_system_task_manager

echo "=== Compiling Submersible Control Unit Host Test Suite ==="
g++ -std=c++20 -Wall -Wextra -O2 test_critical_protection_suite.cpp -o test_critical_protection_suite

echo "=== Executing Submersible Control Unit Host Test Suite ==="
./test_critical_protection_suite

rm -f test_critical_protection_suite
echo "=== Submersible Host Unit Tests Completed Successfully ==="
