cd pi && python3 tests/sim_tests.py            # full suite (~80 s, 122 checks)
python3 tests/sim_tests.py lane signs lights drive obstacle logic v3 vision3   # any subset
python3 tests/smoke_main.py                    # runs main.App with a simulated camera + fake Arduino (START->calibrate->drive)
Synthetic only: validates logic/geometry/robustness, NOT your real signs or camera.
