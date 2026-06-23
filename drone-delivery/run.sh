#!/bin/bash
# Compile and run the Drone Delivery Simulation
# Requires: Java 17+ JDK (javac + java)

echo "Compiling..."
mkdir -p out
find src -name "*.java" > sources.txt
javac -d out @sources.txt

if [ $? -eq 0 ]; then
    echo "Compilation successful. Running simulation..."
    echo ""
    java -cp out com.dronedelivery.Main
else
    echo "Compilation failed."
fi
