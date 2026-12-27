# The path tracer's software model. See the header of preview.cpp.
CXX      ?= g++
CXXFLAGS ?= -O2 -march=native -std=c++17 -Wall -Wextra
DIR      := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))

HEADERS  := $(wildcard $(DIR)*.hpp $(DIR)../bvh/*.hpp)

$(DIR)preview: $(DIR)preview.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) -o $@ $< -pthread

# The same program, stopping if a hardware multiply gets an operand too wide for it.
widths: $(DIR)widths
$(DIR)widths: $(DIR)preview.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) -DCHECK_WIDTHS -o $@ $< -pthread

clean:
	rm -f $(DIR)preview $(DIR)widths
.PHONY: clean widths
