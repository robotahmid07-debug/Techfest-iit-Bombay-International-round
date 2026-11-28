# Meshmerize host simulator

Compiles the real `.ino` (unchanged) against a simulated robot: 14-sensor array with your photo's geometry,
mux + ADC, differential-drive motors, buttons, clock. It scripts the real menu: calibrate -> dry run -> actual run.

    g++ -std=c++17 -O2 -w -I stubs -include ard.h -DFIRMWARE='"../Meshmerize_14CH_LFR.ino"' sim.cpp -o sim
    ./sim --map sample                 # rulebook arena re-created from the PDF figure
    ./sim --map maze --seed 7          # random arena with loops + dead ends + 40x40cm END box
    ./sim --map maze --seed 7 --black  # black line on white track
    ./sim --set 28 1                   # override a setting by index (28 = EXPLORE on); see CfgIdx in the .ino
    ./sim --noise 25 --daxle 100       # ADC noise sigma (counts), sensor-to-axle distance (mm)
    ./sim --settingstest               # drives the Settings menu, checks EEPROM persistence
    ./batch.sh "--set 28 1" 1 24 out.txt && python3 summarize.py "label@out.txt"

Output: DRY/ACT result, graph kind (G graph plan / R raw route), node count, path, odometry vs true shortest path,
`ratioEx` = vs shortest over the edges the dry run actually drove, LED check (`ledViol` = LED lit outside the END box).
Simulated robot: pitch 9 mm, sensor row 80 mm ahead of axle, speed 4.5 mm/s per PWM above 25. Your robot will differ:
this validates the LOGIC, not your motors. Tune NODE_CREEP / KP / KD / speeds on the real arena.
