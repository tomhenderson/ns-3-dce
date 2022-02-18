#!/bin/bash
#
# Program to gather data for 'rate-vs-time' figure
# 
trap ctrl_c INT

function ctrl_c() {
  echo "Exiting"
  exit 1
}

echo "#kernel nHops datarate(Mbps) packets time(s)" >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=5000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=10000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=15000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=20000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=25000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=30000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=35000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=40000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=45000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=50000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=60000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=70000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=80000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=90000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=100000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=5000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=10000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=15000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=20000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=25000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=30000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=35000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=40000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=45000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=50000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=60000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=70000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=80000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=90000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
rm -rf files-* exitprocs elf-cache
command time -o rate-vs-time.dce11.kernel.elf.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=32 --datarate=100000000 --kernel=1 >> rate-vs-time.dce11.kernel.elf.dat
