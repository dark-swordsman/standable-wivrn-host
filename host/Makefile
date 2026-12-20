CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -g -Wall

standable-host: src/main.cpp
	$(CXX) $(CXXFLAGS) -o $@ $< -ldl -pthread

clean:
	rm -f standable-host

.PHONY: clean
