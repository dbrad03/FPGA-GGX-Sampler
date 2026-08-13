# bvh/trace -- stage A of the BVH cache study. No dependencies beyond a C++17
# compiler and pthreads.
#
#   make            build bvh/trace
#   make verify     fetch scenes if needed, then run the brute-force gate
#   make traces     produce the traces sim/bvh_cache_study.py replays
#
# -march=native is deliberate and harmless here: this binary is a measurement
# tool that runs on the workstation, not anything that ships to the Zynq.

CXX      ?= g++
CXXFLAGS ?= -O2 -march=native -std=c++17 -Wall -Wextra
LDFLAGS  ?= -pthread

DIR    := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
TRACE  := $(DIR)trace
REPLAY := $(DIR)replay
OUT    := $(DIR)out
ASSETS := $(DIR)assets

HDRS := $(DIR)bvh.hpp $(DIR)obj.hpp $(DIR)ggx.hpp $(DIR)vec.hpp

.PHONY: all clean verify traces scenes

all: $(TRACE) $(REPLAY)

$(TRACE): $(DIR)trace.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

$(REPLAY): $(DIR)replay.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

scenes:
	@$(DIR)fetch_scenes.sh

# The gate. Nothing downstream is worth reading until this passes on both
# scenes -- see the note in trace.cpp.
verify: $(TRACE) scenes
	$(TRACE) --scene $(ASSETS)/bunny.obj  --name bunny  --verify 10000
	$(TRACE) --scene $(ASSETS)/sponza.obj --name sponza --camera interior --verify 2000

traces: $(TRACE) scenes
	@mkdir -p $(OUT)
	$(TRACE) --scene $(ASSETS)/bunny.obj  --name bunny                    --out $(OUT)
	$(TRACE) --scene $(ASSETS)/sponza.obj --name sponza --camera interior --out $(OUT)

clean:
	rm -f $(TRACE)
