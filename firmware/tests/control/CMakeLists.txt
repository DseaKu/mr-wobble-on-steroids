cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(control_tests)

set(CTRL ${CMAKE_CURRENT_SOURCE_DIR}/../../src/control)

target_include_directories(app PRIVATE ${CTRL})
target_sources(app PRIVATE
	src/main.c
	${CTRL}/comp_filter.c
	${CTRL}/pid.c
	${CTRL}/mlp_int8.c
	${CTRL}/wheel_observer.c
	${CTRL}/nn_model.c
)
