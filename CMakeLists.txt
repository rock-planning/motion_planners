cmake_minimum_required(VERSION 3.10)
project(motion_planners
        VERSION 0.2
        DESCRIPTION "A framework for robot motion planning")

find_package(Rock)

rock_init()
rock_standard_layout()
