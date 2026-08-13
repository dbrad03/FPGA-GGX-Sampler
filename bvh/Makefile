# The BVH tools. No dependencies beyond a C++17 compiler and pthreads, which is
# a property worth keeping -- bvh/render writes PPM rather than PNG for exactly
# that reason. Convert with ImageMagick or Pillow.
#
#   trace   stage A of the cache study: the node-access traces it replays
#   replay  the LRU cache model those traces are replayed through
#   quant   the fixed-point width sweep behind BVH_SCOPING.md S2a
#   render  a path tracer that renders a scene in double precision AND in the
#           arithmetic hdl/axis_bvh_slab2.sv implements, then diffs them
#
#   make            build every tool
#   make verify     fetch scenes if needed, then run the brute-force gate
#   make traces     produce the traces sim/bvh_cache_study.py replays
#   make renders    render both scenes twice -- reference vs the FPGA's own
#                   fixed-point arithmetic -- into bvh/out/ as PPM
#
# -march=native is deliberate and harmless here: this binary is a measurement
# tool that runs on the workstation, not anything that ships to the Zynq.

CXX      ?= g++
CXXFLAGS ?= -O2 -march=native -std=c++17 -Wall -Wextra
LDFLAGS  ?= -pthread

DIR    := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
TRACE  := $(DIR)trace
REPLAY := $(DIR)replay
QUANT  := $(DIR)quant
RENDER := $(DIR)render
OUT    := $(DIR)out
ASSETS := $(DIR)assets

HDRS := $(DIR)bvh.hpp $(DIR)obj.hpp $(DIR)ggx.hpp $(DIR)vec.hpp $(DIR)rays.hpp $(DIR)quant.hpp $(DIR)shade.hpp

.PHONY: all clean verify traces scenes renders

all: $(TRACE) $(REPLAY) $(QUANT) $(RENDER)

$(TRACE): $(DIR)trace.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

$(REPLAY): $(DIR)replay.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

$(QUANT): $(DIR)quant.cpp $(HDRS)
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

$(RENDER): $(DIR)render.cpp $(HDRS)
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

# Reference vs hardware, on both scenes. Sponza's atrium is enclosed and lit
# only through the roof, so it needs the sample count -- see the note in
# render.cpp about why an escape-based estimator is expensive indoors.
renders: $(RENDER) scenes
	@mkdir -p $(OUT)
	$(RENDER) --scene $(ASSETS)/sponza.obj --name sponza --camera interior \
	          --width 720 --height 405 --spp 800 --depth 4 --alpha 0.40 \
	          --exposure 0.5 --mode both --out $(OUT)
	$(RENDER) --scene $(ASSETS)/bunny.obj --name bunny --camera exterior \
	          --width 720 --height 405 --spp 400 --depth 4 --alpha 0.30 \
	          --exposure 0.35 --mode both --oct32 --out $(OUT)

clean:
	rm -f $(TRACE) $(REPLAY) $(QUANT) $(RENDER)
