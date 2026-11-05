CXX = g++
CXXFLAGS = -Wall -std=c++17 -O2 -I../../core

CORE_SRC = ../../core/WooDriveSdk.cpp
CORE_DEP = ../../core/WooDriveSdk.cpp ../../core/WooDriveSdk.h

dual_jog_control: dual_jog_control.cpp $(CORE_DEP)
	$(CXX) $(CXXFLAGS) -o $@ dual_jog_control.cpp $(CORE_SRC)

clean:
	rm -f dual_jog_control
