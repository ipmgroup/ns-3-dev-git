#! /usr/bin/env python3

# A list of C++ examples to run in order to ensure that they remain
# buildable and runnable over time.  Each tuple in the list contains
#
#     (example_name, do_run, do_valgrind_run).
#
# See test.py for more information.
cpp_examples = [
    (
        "lr20xx-range-example --packets=50 --minKm=20 --maxKm=60 --stepKm=20",
        "True",
        "True",
    ),
    (
        "lr20xx-range-example --mode=lora:7:125 --packets=20 --fading=1 --minKm=40 --maxKm=40",
        "True",
        "True",
    ),
]

# A list of Python examples to run in order to ensure that they remain
# runnable over time.  Each tuple in the list contains
#
#     (example_name, do_run).
#
# See test.py for more information.
python_examples = []
