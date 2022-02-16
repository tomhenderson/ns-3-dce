#!/bin/bash
#
# Program to gather data for rate-vs-time ns-3 curve
# 
trap ctrl_c INT

function ctrl_c() {
  echo "Exiting"
  exit 1
}

echo "#kernel nHops datarate(Mbps) packets time(s)" >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=5000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=10000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=15000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=20000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=25000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=30000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=35000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=40000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=45000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=50000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=60000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=70000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=80000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=90000000 --ns3=1 >> rate-vs-time.ns3.dat
command time -o rate-vs-time.ns3.dat -a -f "%e " build/bin/dce-runner build/bin/dce-udp-perf --nHops=4 --datarate=100000000 --ns3=1 >> rate-vs-time.ns3.dat
