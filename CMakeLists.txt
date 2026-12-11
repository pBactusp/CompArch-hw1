cmake_minimum_required(VERSION 4.2)
project(CompArch_hw1)

set(CMAKE_CXX_STANDARD 14)

include_directories(.)


add_executable(CompArch_hw1
        bp.cpp
        bp_api.h
        bp_main.c
        BranchPredictor.h)
