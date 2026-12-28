.PHONY: all run run-nogui testRun testRun-nogui coco clean

all:
	@if [ ! -f build/CMakeCache.txt ]; then cmake -S . -B build; fi
	cmake --build build -j$$(nproc)

run: all
	./build/Detecting_Person --model yolov8n_trt10.engine

run-nogui: all
	./build/Detecting_Person --model yolov8n_trt10.engine --no-gui

testRun: all
	./build/Detecting_Person --model yolov8n_trt10.engine --perf $(ARGS)

testRun-nogui: all
	./build/Detecting_Person --model yolov8n_trt10.engine --no-gui --perf $(ARGS)

coco: all
	./build/Cocomo_Person

clean:
	rm -rf build
