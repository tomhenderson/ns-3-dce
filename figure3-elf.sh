#!/bin/bash
#
# Program to gather data for Figure 5 of Tazaki paper
# 
trap ctrl_c INT

function ctrl_c() {
  echo "Exiting"
  exit 1
}

echo "#kernel nHops datarate(Mbps) packets time(s)" >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=8 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=16 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=24 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=48 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
command time -o output-fig3-elf -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=64 --datarate=100000000 --kernel=1 >> output-fig3-elf
rm -rf files-* exitprocs elf-cache
