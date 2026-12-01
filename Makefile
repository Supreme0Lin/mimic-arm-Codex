.PHONY: all test build sim clean gui gui-sim
all: test
build:
	cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Debug
	cmake --build build/host -j2
test: build
	ctest --test-dir build/host --output-on-failure
	PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s host/tests -v
sim: build
	./build/host/simulator
gui:
	bash tools/run_gui.sh
gui-sim: build
	bash tools/run_gui.sh --simulate
clean:
	cmake --build build/host --target clean
