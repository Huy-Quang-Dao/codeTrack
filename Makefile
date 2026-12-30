PYTHON ?= python3
CXX ?= g++
EIGEN ?= /usr/include/eigen3
MOTION ?= dance1_subject3
MJ := $(shell $(PYTHON) -c "import mujoco,os;print(os.path.dirname(mujoco.__file__))")
MJLIB := $(firstword $(wildcard $(MJ)/libmujoco.so.*))
FLAGS := -std=c++17 -O3 -DNDEBUG -Iinclude/codetrack -I$(EIGEN)

all: build/libcodetrack_sim.so

build/libcodetrack_sim.so: sim/native.cpp $(wildcard include/codetrack/*.h)
	@mkdir -p build
	$(CXX) $(FLAGS) -fPIC -shared -I$(MJ)/include $< $(MJLIB) -Wl,-rpath,$(MJ) -o $@

build/test_law: tests/test_law.cpp $(wildcard include/codetrack/*.h)
	@mkdir -p build
	$(CXX) $(FLAGS) $< -o $@

test: build/test_law
	build/test_law data/reference/$(MOTION).txt config/$(MOTION).params

clean:
	rm -rf build

.PHONY: all test clean
