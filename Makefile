CXX ?= c++
CC ?= cc
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra
CFLAGS := -std=c11 -O2 -Wall -Wextra
INCLUDES := -Isrc -Ithird_party/uselibpng
LIBPNG_PREFIX := $(shell if [ -f /opt/homebrew/include/png.h ]; then echo /opt/homebrew; elif command -v brew >/dev/null 2>&1; then brew --prefix libpng 2>/dev/null; fi)
LIBPNG_INCLUDE := $(if $(LIBPNG_PREFIX),-I$(LIBPNG_PREFIX)/include)
LIBPNG_LIBRARY := $(if $(LIBPNG_PREFIX),-L$(LIBPNG_PREFIX)/lib)
SDK_CXX_INCLUDE := $(shell sdk=$$(xcrun --show-sdk-path 2>/dev/null); if [ -f "$$sdk/usr/include/c++/v1/array" ]; then echo "-isystem $$sdk/usr/include/c++/v1"; fi)

.PHONY: build run test test-electives clean

build: raytracer

uselibpng.o: third_party/uselibpng/uselibpng.c third_party/uselibpng/uselibpng.h
	$(CC) $(CFLAGS) $(LIBPNG_INCLUDE) -Ithird_party/uselibpng -c third_party/uselibpng/uselibpng.c -o uselibpng.o

raytracer: src/main.cpp src/raytracer.cpp src/raytracer.hpp uselibpng.o
	$(CXX) $(CXXFLAGS) $(SDK_CXX_INCLUDE) $(INCLUDES) src/main.cpp src/raytracer.cpp uselibpng.o $(LIBPNG_LIBRARY) -lpng -o raytracer

run: raytracer
	./raytracer $(file)

test: raytracer
	mkdir -p tests/outputs
	cd tests/outputs && ../../raytracer ../inputs/core/ray-sphere.txt
	cd tests/outputs && ../../raytracer ../inputs/core/ray-sun.txt
	cd tests/outputs && ../../raytracer ../inputs/core/ray-color.txt
	cd tests/outputs && ../../raytracer ../inputs/core/ray-overlap.txt
	cd tests/outputs && ../../raytracer ../inputs/core/ray-behind.txt
	cd tests/outputs && ../../raytracer ../inputs/core/ray-shadow-basic.txt

test-electives: raytracer
	mkdir -p tests/outputs
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-expose1.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-expose2.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-suns.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shadow-suns.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-view.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-fisheye.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-panorama.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-plane.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shadow-plane.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-tri.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shadow-triangle.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-aa.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-dof.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-bulb.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shadow-bulb.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-neglight.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shine1.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-shine3.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-bounces.txt
	cd tests/outputs && ../../raytracer ../inputs/electives/ray-rough.txt

clean:
	rm -f raytracer uselibpng.o tests/outputs/*.png
