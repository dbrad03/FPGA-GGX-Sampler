# The path tracer's software model. See the header of preview.cpp.
CXX      ?= g++
CXXFLAGS ?= -O2 -march=native -std=c++17 -Wall -Wextra
DIR      := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))

$(DIR)preview: $(DIR)preview.cpp $(DIR)tri.hpp $(wildcard $(DIR)../bvh/*.hpp)
	$(CXX) $(CXXFLAGS) -o $@ $< -pthread

clean:
	rm -f $(DIR)preview
.PHONY: clean
