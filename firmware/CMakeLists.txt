cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(mr_wobble)

target_include_directories(app PRIVATE src src/control)
target_sources(app PRIVATE
	src/main.c
	src/control/comp_filter.c
	src/control/pid.c
	src/control/mlp_int8.c
	src/control/nn_model.c
	src/control/wheel_observer.c
)

if(CONFIG_WOBBLE_IO_STUB)
	target_sources(app PRIVATE src/io_stub.c)
else()
	target_sources(app PRIVATE src/io_hw.c)
endif()
