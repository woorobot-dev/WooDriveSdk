CXX = g++
CXXFLAGS = -Wall -std=c++17 -O2 -I../../core

CORE_SRC = ../../core/WooDriveSdk.cpp
CORE_DEP = ../../core/WooDriveSdk.cpp ../../core/WooDriveSdk.h

velocity_control: velocity_control.cpp $(CORE_DEP)
	$(CXX) $(CXXFLAGS) -o $@ velocity_control.cpp $(CORE_SRC)

clean:
	rm -f velocity_control
