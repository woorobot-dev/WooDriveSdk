CXX = g++
CXXFLAGS = -Wall -std=c++17 -O2 -I../../core

CORE_SRC = ../../core/WooDriveSdk.cpp
CORE_DEP = ../../core/WooDriveSdk.cpp ../../core/WooDriveSdk.h

read_status: read_status.cpp $(CORE_DEP)
	$(CXX) $(CXXFLAGS) -o $@ read_status.cpp $(CORE_SRC)

clean:
	rm -f read_status
