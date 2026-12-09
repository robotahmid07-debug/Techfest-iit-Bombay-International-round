/*
  v15.1: SENSOR-TO-AXLE DISTANCE FIX.  Measured from the bot photo the array centre is ~205 mm ahead of the
    axle (v14 assumed 82 mm).  The turn pivots about the AXLE, so after an 82 mm creep the axle was ~130 mm short
    of the junction centre and every turn locked ~45 deg off the new line, 130 mm to the side (kinematic check:
    short 0/40/80/120 mm -> heading error 8/20/32/46 deg).  Defaults now NODE creep 340 ms, CREEP mm 215.
    Re-measure CREEP mm with TEST; the axle should end ON the junction centre.  Needs >= ~25 cm between junctions.
*/
/*
  v15 (on top of v14.1):
    * STEERING DEFAULTS now match the proven 14_Channel_Carrier v1.3 demo: KP 8.0 / KD 200 (v14 shipped 3.0 / 60,
      about 3x too soft -> the bot ran wide on every bend and left the line).  EEPROM magic bumped so they load.
    * Sensor sweep = demo method (select channel, 20 us settle, analogRead), mux pins via direct port writes.
      The v6 pipelined sweep is gone (it sampled the mux while it was still switching).
    * MENU rebuilt like the demo: scrolling 3-row list, UP/DOWN move, SELECT enters. BOOST and EXPLORE are items now.
    * SETTINGS rebuilt: list of parameters (UP/DOWN scroll, SELECT edits, UP+/DOWN- change, SELECT back),
      last entry "SAVE & EXIT".
    * VBAT compensation removed (flash).  Setting slot kept so EEPROM layout is unchanged.
*/
/*
  v14.1 (on top of the flash-size-fixed v14; nothing else changed):
    * SELECT hold to save SETTINGS: 0.8 s -> 3 s.   SELECT hold to abort a run: 0.4 s -> 5 s.
    * CALIBRATE now opens a mode picker: HAND (as before) or AUTO (the v1.3 carrier-board sweep:
      4 timed pivots L,R,R,L at half ACT speed with counter-nudges).  Put the bot on the line first.
      The old "CAL auto 0/1" setting is no longer used (kept in the table so EEPROM layout is unchanged).
*/
/*
  ============================================================================
  FLASH-SIZE FIX (applied on top of v14, no behaviour change):
    1. visited-set bitmasks: uint64_t -> byte-array bitset      (-592 bytes)
    2. u8g.print()/Print::printNumber -> tiny num()/chr()       (-102 bytes, incl. below)
       and setFont() called once per frame instead of 23 times
    3. u8g_font_6x10 -> u8g_font_6x10r (same glyphs, ASCII only) (-977 bytes)
    Result: 31440 -> 29770 bytes of flash (limit 30720); RAM unchanged at 1366.
  ============================================================================
*/
/*
  ============================================================================
  MESHMERIZE v14 - Techfest 2026-27, IIT Bombay      Arduino Nano (ATmega328P)
  Team: RoboTech Innovator          14-channel LFR (CD74HC4067 mux -> A7)
  HARDWARE THIS BUILD IS TUNED FOR
    RoboTech Innovator BD LFR board, 14-ch reflectance array,
    1000 rpm motors + 43 mm wheels (~135 mm/rev -> ~180 cm/s at PWM 255 loaded),
    dual TB6612-class driver.  Every value below is still editable in SETTINGS.
  ============================================================================
  NO gyro, NO encoders.  Sensors, heading bookkeeping and drive-time odometry.
  Display : SSD1306 128x64 OLED (U8glib 1.x).  Line colour: auto (white or black).

  WHAT IS NEW IN v14 - the 5% that never reached the box, fixed; SPLIT back ON
   v12 shuffled the hand-rule priority when the MAP had been binned, because a
   fixed hand rule is what makes a wall-follower circle forever in a looped
   arena.  It did not do the same thing when the PLAN failed during the actual
   run - and that turned out to be the entire cause of the 5% of runs that never
   reached the box.  On a mismatch the bot fell back to a fixed left-hand rule,
   and on this arena that rule cycles.  One condition: shuffle after a plan
   mismatch too.

       Techfest sample arena, 450 runs, SPLIT = 1
           fixed hand-rule after a mismatch    391.7 pts   95.3% reached the box
           randomised hand-rule                391.7 pts  100.0% reached the box

       and across the random sets - identical score, completion transformed:
           arena     score    completion, fixed -> randomised
           sparse    411.1       99.7%  ->  100.0%
           Fig.1     366.7       88.4%  ->   98.1%
           dense     309.3       80.9%  ->   89.1%
           xdense    262.3       83.8%  ->   84.4%

   Because the risk that justified it is gone, SPLIT now DEFAULTS TO 1.  On the
   sample arena that is 391.7 points at 100% completion, against 381.2 at 100%
   with SPLIT = 0, so it is now strictly better rather than a gamble.  The switch
   stays, so SPLIT = 0 still gives the conservative v9 map behaviour if you want
   it.

   ALSO TESTED: abandoning the rest of the plan outright after a mismatch, on
   top of the randomised rule.  No gain - 96.9% against 98.1% at Fig.1 density -
   so the plan is still replayed, and only the tie-break changes.

  WHAT WAS NEW IN v13 - the risky half of v10 is now a SWITCH, and it defaults OFF
   Measuring completion rather than route quality turned up something v10..v12
   had been hiding.  On the Techfest sample arena, 450 runs each:

       config                    score   shortest   COMPLETED BOTH RUNS
       v2 graph + explore        332.6       53%          100.0%
       v9  bin on mismatch       385.6       88%          100.0%
       v12 split on mismatch     391.7       88%           95.1%

   Splitting a wrong identity instead of binning the map is worth +6 points of
   EXPECTED score, and costs a 5% chance of never reaching the box at all.  That
   is a real trade, not a free win, and which side of it you want depends on
   whether you are maximising an average or protecting a single competition run.
   It is now SETTINGS > SPLIT 0/1:
       SPLIT = 0  (default)  bin the map on a contradiction, like v9.
                             Slower on average, but on the sample arena it
                             finished 450 runs out of 450.
       SPLIT = 1             split the identity and tolerate ambiguous merges,
                             like v10..v12.  +6 points on average, ~5% risk of
                             not finishing.  Worth it on arenas DENSER than the
                             sample, where it also raises completion slightly
                             (79.1% -> 80.9%) because binning there is fatal.
   Everything else in v10..v12 - loop relaxation, branch propagation, dead-end
   pruning, the randomised fallback - is unconditional, because all of those
   measured as free or better on every arena tried.

  WHAT WAS NEW IN v12 - the fallback no longer walks in circles
   Instrumenting the bad runs showed that EVERY SINGLE dry-run failure is one
   chain, and only one:
       node table overflows -> graph is binned -> bot drops to wall-following
       -> the fixed hand rule CYCLES on a looped arena -> 180 s clock runs out
   The last link is the one worth attacking, because a fixed left-hand rule is
   exactly what makes a wall-follower loop forever in a maze that has cycles -
   the walk becomes periodic and never escapes.  v12 shuffles the L/S/R priority
   with a cheap LCG whenever the map has been binned.  The walk stops being
   periodic, the arena gets covered instead of circled, and the bot finds the
   box.  Nothing changes while the graph is healthy.

       arena        dry-run failures      worst run       score
       Fig.1 ~28       1.0% -> 0.8%     99.4 -> 74.4    365.1 -> 365.3
       dense ~36       8.8% -> 3.2%     24.7 -> 98.7    301.2 -> 307.0
       xdense ~47      9.2% -> 5.2%     -0.5 -> 74.3    259.7 -> 262.8

   The mean barely moves; the WORST CASE improves enormously, which is the point.
   A run that times out scores about 25.  One that finishes scores 250+.

   ALSO TESTED AND REJECTED THIS ROUND (all measured, none shipped):
     * PLAN_MAX overflow - never happens, 0.0% at every density.  Not a bug.
     * MAX_NODES 44 and 52 - WORSE at Fig.1 density (362.8 and 363.2 against
       367.8) and the worst case goes negative, because a bigger table buys more
       exploring and the dry run then overruns 180 s.  36 is correct.
     * An explicit exploration budget - swept 18..33 nodes; 33, which is what
       MAX_NODES-3 already gives, is optimal or tied at every density.
     * Exploring away from the end box first - +6.5 at Fig.1 density but -9.5
       when dense.  Inconsistent, so rejected.
     * Merging aggressively under table pressure - no effect; the dense arenas
       genuinely need more nodes than the table holds, duplicates are not it.

  WHAT WAS NEW IN v11 - dead ends are pruned out of the map as they are confirmed
   A dead end can never lie on a shortest route - planShortest() already refuses
   to pass through one - and it can never hold an unexplored frontier either.
   Once the bot has walked back out of one, its table slot is pure overhead, and
   it is always the most recently allocated node (nothing can be created between
   going in and coming back out).  v11 marks the parent's exit "leads nowhere"
   and hands the slot back.
       Fig.1 arena: 29 graph nodes needed -> about 20 after pruning.

   THE CATCH, and why an earlier attempt at this LOST 14 points: the exploration
   brake watches nNodes, so handing slots back silently buys MORE exploring, and
   at 1 point per second of dry run that extra exploring does not pay unless the
   table was actually the binding constraint.  v11 therefore brakes on nodes
   EVER created, not on nodes currently held.  The two effects are now separate:
   pruning frees space, the brake still stops at the same point it always did.

       arena            v10      v11     graph binned     failures
       sparse ~20      411.7    411.1     0.0% -> 0.0%     1.9% -> 1.9%
       Fig.1  ~28      365.8    366.1     2.5% -> 2.2%    12.8% -> 12.8%
       dense  ~36      293.6    302.6    18.4% -> 13.1%   25.3% -> 22.5%
       xdense ~47      255.0    259.3    23.1% -> 13.4%   16.6% -> 15.9%

   So it is free where the table was never tight and worth 4-9 points where it
   was, which is exactly the case the competition arena might turn out to be:
   Fig.1 needs 29 of 36 slots before pruning and about 20 after.

  WHAT WAS NEW IN v10 - a wrong guess no longer destroys the map
   Up to v9, the moment the graph contradicted itself - the recorded edge said
   this junction was node X, the junction in front of the sensors said otherwise
   - the ENTIRE map was binned and the bot fell back to the raw route it had
   physically driven.  That is a 170-point event, and it was firing on 19% of
   runs.  But the contradiction does not prove the map is wrong; it proves ONE
   identity was wrong, and that identity came from a metric guess.  v10
   disbelieves the guess instead of the map: it forgets that single link and
   lets a fresh node be allocated for where the bot actually is.  Likewise an
   ambiguous merge (two equally good candidates) now simply declines to merge -
   a duplicated junction makes the map redundant, never invalid - where v3..v9
   treated it as fatal.
       graph binned   18.8%  ->  2.5%        (40 arenas, Fig.1 density)
       score          355.4  ->  368.6
   The trade is honest and worth stating: more runs now follow a slightly
   imperfect plan, so "deviated from the planned route" rises from 5.4% to
   11.2%.  That costs the shortest-path bonus on those runs but the bot still
   finishes and still banks checkpoints, dry-run completion and the LED, which
   is why the average is +13 even so.

   ALSO TESTED AND REJECTED: quarantining the suspect node from the planner
   (no measurable effect, 365.4 vs 367.5), and exit-mask union (-5).

   MEASURED AGAINST THE CLASSICAL TECHNIQUES, Fig.1 sample arena:
       left-hand LSRB + compression      285.3     0% shortest
       right-hand RSLB + compression     293.7     0% shortest
       graph planner, no exploration     285.3     0% shortest
       v7                                335.0    54% shortest
       v10 (this)                        385.8+   88% shortest
   LSRB compression is provably optimal only on a maze with no loops.  Fig.1 has
   FIVE independent loops (29 nodes, 33 edges), which is exactly why the classic
   wall-follower tops out at zero shortest-path bonuses here, and why it also
   fails outright on 15% of looped arenas where the rule cycles.

  WHAT WAS NEW IN v9  - the correction now reaches the whole graph, not just the loop
   v8 corrected only the nodes lying ON the closed loop.  Everything hanging off
   it - dead-end stubs, side branches explored earlier - kept its stale position
   and went on poisoning later merges.  v9 carries each loop node's correction
   outward into the branch behind it, so the whole connected graph moves with the
   closure.  Across 40 random arenas at Fig.1 density that is worth +8 points,
   lifts shortest-path from 65% to 70%, and drops run failures from 7.1% to 5.4%.
   No new setting: it is part of RELAX pct, and the EEPROM layout is unchanged
   from v8, so saved settings carry over.

   ALSO MEASURED AND REJECTED THIS ROUND (all tested, none shipped):
     * exit-mask union instead of binning the graph on a mismatch - cuts graph
       loss 18.8%->15.0% but converts it into run failures, net -5
     * raising DRY speed - looks like free points until odometry noise is scaled
       with speed, which is what really happens; then 130 is already the optimum
       (DRY 190 scores 327 against 347)
     * A*-bounded "useful frontiers only" exploration - 12 s faster but it skips
       junctions, and at 25 points per checkpoint that loses more than it saves
       (342 against 353)

   WHERE THE DRY RUN'S TIME ACTUALLY GOES, measured at Fig.1 density:
       75 s total = 54 s driving + 17 s node handling (83 node events x 201 ms)
                    + 4 s u-turns.  Driving dominates, and it is already at the
       speed/noise optimum, so the remaining lever is fewer node events, i.e. a
       smarter exploration order - not a faster motor.

  WHAT WAS NEW IN v8  - LOOP-CLOSURE RELAXATION  (the one real algorithm change)
   Closing a loop tells you exactly how far the dead reckoning drifted around it.
   Every version up to v7 threw that away: on a merge it snapped the robot onto
   the stored node and left every node on the loop sitting at its drifted
   position, so the NEXT merge had to work with the same stale error.  v8 feeds
   the discrepancy back around the loop instead - anchored at the node the leg
   started from, rising to the full correction at the node just closed onto.
   That is single-loop pose-graph relaxation, and it costs one walk down the
   distance field the merge test already computed.  No extra driving, no extra
   sensors.  Strength is the RELAX % setting (0 = old behaviour, 100 = default).

   Relaxation also INVERTS the merge tolerance.  With stale positions a loose
   gate merged the wrong junctions, so v2..v7 kept MERGE pct at 6.  With the
   loop corrected, a missed closure costs far more than a wrong one - measured
   across 40 arenas, pct 8 beats 6, and both beat anything tighter badly
   (pct 3 scores 282 against 352 at pct 8).  MERGE pct now defaults to 8.

   MEASURED, Techfest sample arena (Fig.1), rulebook scoring, 24 runs each over
   4/7/10% per-leg odometry noise:
       config                     cp   t_dry   shortest   t_act    TOTAL
       v2 baseline as uploaded   4/4   30.9 s       0 %   15.0 s   284.1
       v2 baseline + EXPLORE     4/4   92.3 s      12 %   34.7 s   243.5
       v7                        4/4   71.2 s      54 %   12.2 s   335.0
       v8  (this)                4/4   76.5 s      88 %   11.9 s   385.8
   and across 40 random arenas with the real geometry:
       at Fig.1 density   v2 273.9 -> v7 336.4 -> v8 353.1   (shortest 16->56->68%)
       at ~36-node density v2 214.2 -> v7 266.2 -> v8 291.6  (shortest  8->32->46%)
   NOTE the baseline cannot win the sample arena at ANY tuning while MAX_NODES is
   28: Fig.1 needs 29 graph nodes, so exploration dies before the graph closes
   and "shortest" is 0% for every configuration.  36 is not optional.

  WHAT WAS NEW IN v7  - re-validated against the REAL rulebook, umbrella array
   Everything in v3..v6 had been tuned against a scorer in which the shortest-path
   bonus was unreachable.  The rulebook says T = 150 - t_act is awarded ONLY if the
   route is the shortest, so S+T together are worth ~170 points and every earlier
   decision had to be re-measured.  Leave-one-out ablation, 40 arenas x 4 seeds at
   Fig.1 density, 7% per-leg odometry noise:
       NODE_BUDGET  (stop exploring before the table fills)   worth +68 pts  KEPT
       MERGE_CAP    (v6's cap on the merge radius)            worth  -2 pts  REMOVED
       AMBIG_BAD / END_TRUNC / FRONTIER_GUARD / FREEZE_PATH / END_BLOCK
                    - no measurable effect, but they are the guards against
                      PHYSICAL failures the simulator cannot model.  KEPT.
       dead-end slot reclamation  -14 pts  REJECTED (frees table space, but the
                      freed space is spent on dry-run time at 1 point per second)
       edge-length averaging over repeat traversals  0 pts    REJECTED
   * BATTERY-VOLTAGE ODOMETRY COMPENSATION (new setting VBAT comp, default OFF).
     Every distance in the graph is (pwm - deadband) x time, which silently assumes
     the battery never sags.  It does, and the error is systematic - every edge
     measured late in the run reads LONG - which is exactly what breaks loop
     closure.  Modelled as 15% speed lost over 120 s it costs 8 points and lifts
     the graph-fallback rate from 12.5% to 16.0%; compensating recovers +5.5 and
     puts the fallback rate back to 13.0%.  Needs a resistor divider from the
     battery to A3 (the only free pin).  Self-referencing: the run captures its own
     reference at the start, so no absolute calibration is needed.  Leave it OFF
     until the divider is fitted - with nothing on A3 the pin floats.
   * UMBRELLA-ARRAY EXIT EVIDENCE.  The array is 8 sensors in a straight middle bar
     (bits 3..10) with 3 per swept-back wing (bits 0..2, 11..13).  An exit used to
     need 2 of the 3 wing sensors.  On a swept array the wings reach a side branch
     LATER than the middle bar, so the two middle-bar end sensors on that side
     (bits 3,4 and 9,10) see the branch first.  They now count as evidence too -
     but only while the core is holding the main line AND the line is centred to
     within MID_CENTER_TOL, because an off-centre main line can itself reach those
     sensors and would otherwise invent an exit that does not exist.

  WHAT WAS NEW IN v6  - sensing, calibration and turn stability
   * PIPELINED MUX SAMPLING.  The ATmega samples its ADC input during the first
     ~1.5 ADC clocks of a conversion and then HOLDS it, so the external mux can
     be pointed at the NEXT sensor while the present one is still converting.
     The 20 us settle now happens inside a conversion we are already waiting
     for instead of in series with it.
   * ADC PRESCALER /64 instead of /32.  /32 clocks the ADC at 500 kHz, well over
     the 200 kHz the datasheet allows for full 10-bit accuracy, so the bottom
     bits were noise.  /64 is 250 kHz and, thanks to the pipelining above, a
     full 14-sensor sweep still costs ~0.73 ms of the 2 ms control period -
     less than the 0.64 ms the old /32 serial version used, with real accuracy.
   * refWidth IS NOW MEASURED FROM THE SWEEP.  It was taken from a single
     centred snapshot, and it is the divisor in thick10() - so it scales the
     junction wide-cue, the straight-exit vote and the END-box test.  On a
     synthetic 14-sensor array with +-35% gain spread, 0..250 LSB offset spread
     and +-12 mm of operator centring error it came out 2, 3 OR 4 for the same
     30 mm line, and when it came out low a perfectly normal line read as
     "wide": a 1.1% false junction cue on open track, rising to 35% on a 16 mm
     line.  v6 histograms how many sensors the line lights all the way across
     the sweep and takes the 90th percentile - the widest a normal line ever
     reads.  That gives 3 every single time and 0.00% false wide cues at every
     line width tested.  The top 10% is discarded because the sweep is a pivot
     and the line crosses at an angle at its extremes; taking the plain maximum
     instead reads 4 and makes the straight-exit vote pass on a junction patch
     39% of the time, which would put phantom exits in the graph.
   * POLARITY DETECTION WAS TESTED AND LEFT ALONE.  A per-sensor sweep vote was
     tried in its place on the same model and was WORSE - 97.5% vs 100% at
     nominal spread, and 50% on a narrow line, because sensors 5 and 8 sit only
     half on the line and cast coin-flip votes.  The existing centre-vs-outer
     average is correct 100% of the time out to 25 mm of centring error and only
     starts to fail when offset spread exceeds the line contrast itself.
   * DEADBAND AUTO-MEASURE in menu > TEST.  accScale and the planner's junction
     cost both divide by (pwm - DEADBAND), so a guessed deadband skews every
     distance in the graph.  TEST now ramps a slow pivot until the array sees
     the line move, and saves the breakaway PWM to SETTINGS automatically.
     It runs BEFORE the creep test, because CREEP mm must be measured after it.
   * CALIBRATION SWEEP IS SLOWED.  autoSweep() pivoted at TURN pwm, which on
     1000 rpm motors is ~1100 deg/s - it blew straight past the line.  Capped.
   * TURN-SIDE WING GATE.  A left pivot brings the new branch in from the LEFT
     of the array while the OLD line exits to the right, so a core lock that
     happens before the turn-side wing has seen anything is not the branch -
     it is the line we are leaving, or the junction patch.  The lock now waits
     for that wing, with a timeout fallback so it can never hang.
   * SPEED-SCALED STEERING (new setting PID x speed, default on).  Path
     curvature is differential/speed, so a fixed correction over-steers at creep
     and under-steers at boost.  The correction is now scaled by
     curSpeed/ACT speed: tuning done at ACT speed is unchanged, while approach
     and boost both get the authority they actually need.

  WHAT WAS NEW IN v5  - all of v4, made tolerant of a creep that overshoots
   * ENTRY BRAKE.  The detector fires the instant a wing touches the side line,
     and that check runs BEFORE the approach-speed branch, so a clean
     perpendicular T is entered at full ACT speed (~112 cm/s) while the creep
     only COMMANDS ~63 cm/s.  The whole 130 ms was being spent coasting, so the
     axle stopped ~25-35 mm past the junction centre.  scanNode() now short-
     brakes for NODE_ENTRY_BRAKE_MS first whenever it is entered fast.
   * OVERSHOOT-TOLERANT EXIT LATCH.  An exit used to need 2 of the 3 wing
     sensors on that side.  A branch that only just reaches the array - skewed
     entry, or a creep that ends early - can light only one, and a missed exit
     corrupts the graph for the rest of the run.  A sustained wing signal
     (WING_RUN_MIN consecutive reads) now also counts, but ONLY while the core
     still holds the main line: if the core is empty we are off the line, not
     at a branch, so this cannot invent exits while drifting.
   * PIVOT RECOVERY LADDER.  An overshooting creep leaves the outgoing line
     offset from the pivot centre, so the array can sweep past the 4-sensor core
     window and the turn used to fail the whole run with TURN FAIL.  Now:
     retry at 2/3 PWM (a slow pivot overshoots the lock window far less), then,
     only when no side line has to be skipped, accept the line anywhere on the
     14-sensor array and slow-finish into the centre.  The robot is never
     translated during recovery - after a timeout its heading is unknown, so
     driving blind would make things worse.
   * The straight-exit vote was already overshoot-proof in both directions: past
     the junction the centre sees nothing, short of it the centre is too wide.

  WHAT WAS NEW IN v4  (all five v3 fixes kept, plus:)
   * DEFAULTS RE-TUNED for the 1000 rpm / 43 mm drivetrain.  v3's node creep
     (130 PWM for 210 ms) travels ~200 mm on this gearing - it overshot every
     junction.  v4 creeps 90 PWM for 130 ms = ~82 mm, one sensor-to-axle length.
   * MERGE RADIUS CAP: the loop-closure tolerance used to grow without bound
     (base + 6% of loop length), so on a long loop it exceeded the arena's grid
     pitch and merged two DIFFERENT junctions.  It is now capped at
     base + 1.2 x the shortest edge seen, which is a lower bound on the pitch.
   * PLANNER NODE COST is derived at run time from NODE creep + COOLDOWN and the
     ACT speed instead of the fixed 6.  On this hardware the true cost of passing
     a junction is ~85 distance units, not 6, so the old planner under-valued
     junction-heavy detours by ~14x.
   * A frontier route is never planned THROUGH the end box (arriving there ends
     the dry run), and the START stub learns its real exits instead of setting
     graphBad if the start happens to sit on a junction.
   * SENSOR VIEW shows free SRAM so the Nano's 2 KB limit can be checked.

   MEASURED on the bundled simulator (60 generated arenas x 4 seeds, rulebook
   score, EXPLORE on, 7% per-leg odometry noise):
     v3 defaults  342.8 pts   17% graph fallback   4.6% run failures   87% coverage
     v4 defaults  388.7 pts    9% graph fallback   1.7% run failures   96% coverage

  TUNE THESE TWO ON THE TRACK FIRST
   1. menu > TEST, then measure how far the bot creeps, and put that in
      SETTINGS > CREEP mm.  ALL odometry scales from this one number.
   2. KP/KD.  v4 ships KP=3.0 KD=60 because this drivetrain is ~2.4x faster than
      the one v2/v3 were tuned on and the old KP=5.0 KD=100 will weave.  Raise KP
      until it just starts to weave on a straight, back off 25%, then raise KD
      until the weave damps out.

  WHAT WAS NEW IN v2
   * SETTINGS menu: ~27 parameters (KP, KD, every speed, U-turn speed, timings,
     planner weights ...) editable on the robot with the 3 buttons, saved to
     EEPROM, restored at boot.  Defaults: KP=5.0  KD=100  U-turn PWM=140.
   * PLANNER = 1 (default): junction GRAPH (<=28 nodes) + frontier exploration
     in the dry run + Dijkstra (turn-cost aware, BOOST aware) for the actual run.
     PLANNER = 0 : old left-hand-rule + 'B' turn-string compression.
   * Junction U-turn (sensor-locked, skips side lines) for backtracking.

  HOW A JUNCTION IS RECOGNISED WITHOUT ENCODERS (planner 1)
   * absolute heading is exact (every 90 deg turn is known);
   * distance between nodes = drive time x PWM (dead reckoning, 1 unit ~ 2048 PWM*ms);
   * a KNOWN edge always arrives at the known node (identity from the graph, and
     position is re-anchored there, so drift never accumulates on known paths);
   * a NEW edge is merged with an old junction only if ALL hold: same absolute
     exit pattern, that node's matching exit still unexplored, and dead-reckoned
     position within MERGE_BASE + MERGE_PCT% of the distance walked since the
     last anchor.  Several candidates => 'ambiguous' flag; any inconsistency =>
     'graphBad' and the bot falls back to the raw physical route.

  STATE MACHINE
    IDLE -> CALIBRATE | DRY_RUN | ACTUAL_RUN | SENSOR_VIEW | SETTINGS | TEST
    run  : FOLLOW -> (void) dead-end U-turn / (END) LED+stop / (node) creep,
           latch exits, decide, sensor-locked pivot, cooldown -> FOLLOW

  BUTTONS : UP(A2) boost toggle / value+     DOWN(A1) next item / value-
            SELECT(A0) go / lock / next      SELECT hold = save&exit / abort run
  ============================================================================
*/

#include "U8glib.h"
#include <EEPROM.h>
#include <avr/pgmspace.h>
#include <string.h>

U8GLIB_SSD1306_128X64 u8g(U8G_I2C_OPT_DEV_0 | U8G_I2C_OPT_NO_ACK | U8G_I2C_OPT_FAST);

// ============================================================================
// 1. PINS (unchanged from your board) + NEW red END LED
// ============================================================================
#define right_motor_forward   10
#define right_motor_backward  11
#define left_motor_forward     3
#define left_motor_backward    9
#define right_motor_speed      6
#define left_motor_speed       5
#define BUTTON_UP_PIN         A2
#define BUTTON_SELECT_PIN     A0
#define BUTTON_DOWN_PIN       A1
#define S0   4
#define S1   7
#define S2   8
#define S3  12
#define SIG_PIN A7
#define led 13
#define END_LED_PIN 2          // D2 -> 220..330R -> red LED -> GND  (A3 is also free)

// ============================================================================
// 2. COMPILE-TIME CONSTANTS  (everything speed/PID/timing related that matters
//    on the track is in the runtime SETTINGS table below instead)
// ============================================================================
#define N_SENS             14
#define MUX_SETTLE_US      20      // only paid once per sweep now (see sampleAll)
#define ADC_PRESCALER_BITS 0x06       // v6: /64 = 250 kHz, inside the datasheet's 200..1000 kHz
                                      // 10-bit window.  /32 was 500 kHz: fast but the low bits
                                      // were noise.  If you go to /128, raise ADC_HOLD_US to 16.
#define ADC_HOLD_US         10        // v6: wait for the ADC sample-and-hold (1.5 ADC clocks = 6 us at /64)
#define ADMUX_SIG   ((1 << REFS0) | 7) // v6: AVcc reference, ADC channel 7 = A7 = mux SIG
#define MID_CENTER_TOL       8        // v7: |linePosition()| under which middle-bar bits prove a branch
#define MID_RUN_MIN          3        // v7: consecutive reads of those bits that count as an exit
#define FORCE_POLARITY     (-1)       // -1 auto (white-on-black AND black-on-white), 1/0 force
#define CAL_WINDOW_MS      60000UL
#define CAL_SAMPLES        32
#define CAL_SWEEP_AVG       4      // readings averaged per sweep sample (keeps noise out of min/max)
#define CAL_MIN_SPAN       100
#define CAL_MIN_GOOD       12
#define ACTIVE_NORM        128
#define WING_ACTIVE_NORM   100
#define NOISE_NORM         56
#define HYST_NORM          30      // an active sensor stays active until it falls this far below its threshold
#define STALE_US         8000UL    // sensor history older than this is discarded (after blocking delays)

// lateral sensor position, centre pitch = 10 units (derived from your photo)
const int16_t SENSOR_POS[N_SENS] PROGMEM = {
  -68, -61, -50,  -35, -25, -15, -5, 5, 15, 25, 35,  50, 61, 68
};

#define MASK_PEAK_L   0x0001u
#define MASK_EDGE_L   0x0006u
#define MASK_CENTER   0x07F8u
#define MASK_EDGE_R   0x1800u
#define MASK_PEAK_R   0x2000u
#define MASK_WING_L   0x0007u
#define MASK_WING_R   0x3800u
#define MASK_OUTER    0x3807u
#define MASK_CORE     0x01E0u
#define MASK_MIDL     0x0018u      // v7: middle-bar left end  (sensors at -35, -25)
#define MASK_MIDR     0x0600u      // v7: middle-bar right end (sensors at +25, +35)

#define CONTROL_PERIOD_US  2000UL
#define BOOST_THICK_MAX_X10 13
#define BOOST_CUT_MIN_DROP 40
#define BOOST_CUT_BRAKE_MS 10
#define ENDBOX_RATIO_X10   20
#define END_EXTRA_MS      300
#define END_BACKOUT_MARGIN_MS 60      // extra reverse after the array is clear of the END box
#define NODE_BRAKE_REV_MS   8
#define NODE_BRAKE_HOLD_MS 40
#define NODE_SETTLE_MS     15
#define REARM_QUIET_MS     20
#define VOID_CONFIRM_MS    25
#define GAP_PROBE_MS       60
#define BRAKE_REV_MS       10
#define BRAKE_HOLD_MS      40
#define BRAKE_REV_PWM     120
#define PIVOT_LEAVE_MAX_MS  600
#define PIVOT_TIMEOUT_MS   2600
#define PIVOT_STABLE_SAMPLES  2
#define PIVOT_SETTLE_MS     30
#define PIVOT_SLOW_PWM      70
#define PIVOT_BRAKE_PWM     90
#define PIVOT_RECOVER_MS   350
#define PIVOT_ALIGN_MS     450          // max slow finish of an any-line U-turn
#define NODE_ENTRY_BRAKE_MS 12          // v5: kill the entry speed before the timed creep
#define WING_RUN_MIN         3          // v5: consecutive wing reads that also prove a side exit
#define PIVOT_WING_GATE_PCT 60          // v6: % of PIVOT_TIMEOUT after which the wing gate is dropped
#define CAL_AUTO_STEP_MS   500          // v14.1: one v1.3 sweep step (300 analogRead sweeps ~ 0.5 s on the carrier board)
#define CAL_SWEEP_PWM_MAX   80          // v6: calibration pivots must be slow enough to see the line
#define DEADB_TEST_MIN      10          // v6: deadband ramp
#define DEADB_TEST_MAX     120
#define DEADB_TEST_STEP      2
#define DEADB_TEST_DWELL   150          // ms held at each PWM step
#define DEADB_TEST_MOVE      8          // linePosition() shift that counts as "the wheels moved"
#define LOOP_MIN_PERIOD     4
#define LOOP_MAX_PERIOD    10
#define RAW_MAX            64
#define EE_PATH_MAX        64
#define DRY_TIME_LIMIT_MS  180000UL
#define ACT_TIME_LIMIT_MS  150000UL
#define START_DELAY_MS      1500
#define ABORT_HOLD_MS       5000   // v14.1: hold SELECT 5 s to abort a run
#define DISPLAY_PERIOD_MS    200

// ---- junction graph
#define MAX_NODES   36          // v3: 28 was not enough for a fully explored arena
// Visited-set bitmask as a byte array: a uint64_t needs the __ashldi3/__lshrdi3 helpers and bulky
// 8-byte inline ops at every use on AVR; byte-array bit tests are far smaller and any MAX_NODES works.
#define BS_BYTES ((MAX_NODES + 7) / 8)
// Macros, not functions: the Arduino IDE inserts auto-prototypes above the FIRST function in the
// file, and a function here would put them above the enum/struct types they need.
#define bsGet(b, i)  ((b)[(i) >> 3] & (1 << ((i) & 7)))
#define bsSet(b, i)  ((b)[(i) >> 3] |= (1 << ((i) & 7)))
#define MM_PER_UNIT  4                // graph distances are in 4 mm units (scaled from the measured creep distance)
#define NODE_PASS_COST 6              // planner: cost of passing a junction
#define PLAN_MAX    48
#define K_JUNC 0
#define K_START 1
#define K_DEAD 2
#define K_END 3

// ---- EEPROM map
#define EE_CAL_ADDR    0
#define EE_PATH_ADDR  64
#define EE_CFG_ADDR  200
#define EE_CAL_MAGIC  0xA7
#define EE_PATH_MAGIC 0x5C
#define EE_CFG_MAGIC  0xCD      // v15.1: new creep defaults

// ============================================================================
// 3. RUNTIME SETTINGS TABLE  (edit on the robot: menu -> SETTINGS)
// ============================================================================
enum CfgIdx : uint8_t {
  P_KP10, P_KD, P_DRY_SPD, P_ACT_SPD, P_BOOST_SPD, P_APPR_SPD, P_CREEP_PWM,
  P_TURN_PWM, P_UTURN_PWM, P_MAX_REV, P_ACCEL, P_NODE_CREEP, P_END_CONF,
  P_COOLDOWN, P_BOOST_ERR, P_BOOST_ARM, P_WIDE_X10, P_PIVBRK, P_PLANNER,
  P_PRIO, P_TURN_COST, P_BOOST_COST, P_MERGE_BASE, P_MERGE_PCT, P_BOOST_DRY,
  P_RUN_DISP, P_UTURN_DIR, P_DEADB, P_EXPLORE, P_EXPLORE_S, P_CREEP_MM, P_CAL_AUTO,
  P_PIDSCL, P_VBAT, P_RELAX, P_SPLIT, P_RANDAFTER, N_CFG
};
//                                   KP10 KD   DRY  ACT  BST APPR CRP TURN UTRN REV ACC NCRP ENDC COOL BERR BARM WIDE PBRK PLAN PRIO TCST BCST MBAS MPCT BDRY RDSP UDIR
// v4 defaults for 1000 rpm / 43 mm / TB6612.  CREEP mm MUST be re-measured with
// menu > TEST after changing CREEP pwm / NODE creep - the odometry scale is derived from it.
//   creep  : 90 PWM x 130 ms ~= 82 mm  (one sensor-to-axle length; v3 travelled ~200 mm)
//   speeds : ACT 150 ~= 112 cm/s, BOOST 210 ~= 150 cm/s, APPROACH 75 ~= 49 cm/s
//   TURN cost 60 units ~= the 225 ms a 90 deg pivot really costs at TURN pwm 140
const int16_t  CFG_DEF[N_CFG]  PROGMEM = { 80, 200, 130, 150, 210, 75, 90, 140, 160, 90, 3, 480, 110, 80, 12, 150, 15, 22, 1, 0, 60, 65, 35, 8, 0, 0, 1, 25, 0, 90, 215, 0, 1, 0, 100, 1, 40 };
const int16_t  CFG_MIN[N_CFG]  PROGMEM = { 0, 0, 30, 30, 30, 30, 30, 40, 40, 0, 1, 60, 60, 20, 3, 0, 11, 0, 0, 0, 0, 20, 5, 0, 0, 0, 0, 0, 0, 10, 20, 0, 0, 0, 0, 0, 0 };
const int16_t  CFG_MAX[N_CFG]  PROGMEM = { 300, 600, 255, 255, 255, 200, 150, 255, 255, 150, 20, 600, 500, 400, 60, 600, 30, 60, 1, 1, 300, 100, 120, 60, 1, 1, 1, 100, 1, 170, 250, 1, 1, 1, 100, 1, 250 };
const uint8_t  CFG_STEP[N_CFG] PROGMEM = { 1, 5, 5, 5, 5, 5, 5, 5, 5, 5, 1, 10, 10, 10, 1, 10, 1, 1, 1, 1, 5, 5, 5, 1, 1, 1, 1, 5, 1, 10, 1, 1, 1, 1, 5, 1, 5 };
const char CFG_NAME[N_CFG][14] PROGMEM = {
  "KP x0.1", "KD", "DRY speed", "ACT speed", "BOOST spd", "APPROACH", "CREEP pwm",
  "TURN pwm", "UTURN pwm", "MAX reverse", "ACCEL/cyc", "NODE creep", "END conf ms",
  "COOLDOWN", "BOOST err", "BOOST arm", "WIDE x10", "PIVOT brk", "PLANNER 0/1",
  "PRIO 0=L 1=R", "TURN cost", "BOOST cost%", "MERGE base mm", "MERGE pct", "BOOST dry",
  "RUN display", "UTURN 0=L1=R", "DEADBAND", "EXPLORE 0/1", "EXPLORE sec", "CREEP mm", "CAL auto 0/1",
  "PID x speed", "VBAT comp", "RELAX pct", "SPLIT 0/1", "RAND after N"
};
int16_t cfg[N_CFG];

// ============================================================================
// types
// ============================================================================
enum State : uint8_t { STATE_IDLE, STATE_CALIBRATE, STATE_DRY_RUN, STATE_ACTUAL_RUN,
                       STATE_FINISHED, STATE_SENSOR_VIEW, STATE_SETTINGS, STATE_TEST };
enum Screen : uint8_t { SCR_MENU, SCR_CAL1, SCR_CAL2, SCR_RUN, SCR_DONE, SCR_VIEW, SCR_MSG, SCR_SET, SCR_CALMODE };
enum MsgId : uint8_t { MSG_NONE, MSG_CAL_OK, MSG_CAL_BAD, MSG_CAL_CANCEL, MSG_NO_CAL,
                       MSG_NO_PATH, MSG_TURN_FAIL, MSG_ABORT, MSG_STARTING, MSG_SAVED,
                       MSG_DEADB };
enum RunResult : uint8_t { RES_END, RES_ABORT, RES_FAIL };

struct Exits { bool L, S, R, endBox; };
struct CalData { uint8_t magic, whiteHigh, refWidth, boost; uint16_t minV[N_SENS]; uint16_t maxV[N_SENS]; };
struct PathData { uint8_t magic, len; char p[EE_PATH_MAX]; };
struct CfgData { uint8_t magic, n; int16_t v[N_CFG]; };

struct GNode {                 // 15 bytes
  int16_t x, y;                // dead-reckoned position (units)
  uint8_t mask;                // bits0..3 = exits present (abs N,E,S,W), bits4..5 = kind
  uint8_t bk;                  // 4 x 2 bit: exit dir used on the TARGET side of each edge
  uint8_t cr;                  // 4 x 2 bit: corners along each edge (saturating at 3)
  int8_t  to[4];               // target node; -1 unexplored; -2 no exit
  uint8_t len[4];              // edge length (units)
};

// ============================================================================
// globals
// ============================================================================
uint16_t rawV[N_SENS];
uint8_t  norm[N_SENS];
uint8_t  actThr[N_SENS];
uint16_t minV[N_SENS], maxV[N_SENS], baseV[N_SENS], scl[N_SENS];
uint16_t goodMask = 0;
bool     whiteHigh = true;           // = "line reads HIGH adc"
uint8_t  refWidth = 3;
uint8_t  goodCnt = 0, endMinActive = 12;
bool     calValid = false;
uint16_t actMask = 0;                  // clean mask: median-filtered, hysteresis, isolated pixels removed
uint16_t actMaskRaw = 0;               // hysteresis state before isolated-pixel removal
uint8_t  nH1[N_SENS], nH2[N_SENS];     // last two normalised readings (median-of-3 in time)
uint32_t lastReadUs = 0;
uint8_t  actCnt = 0, ctrCnt = 0, noiseCnt = 0;

State    state = STATE_IDLE;
Screen   scr = SCR_MENU;
MsgId    msgId = MSG_NONE;
uint8_t  menuItem = 0;
#define  MENU_ITEMS 8
uint8_t  cfgSel = 0;
bool     setEdit = false;             // v15: SETTINGS is editing the value (true) or scrolling the list (false)
bool     boostMode = false;
bool     endLedOn = false;
bool     btnPrev[3] = {false, false, false};
uint32_t btnT[3] = {0, 0, 0};
bool     rpOn[3] = {false, false, false};
uint32_t rpT[3] = {0, 0, 0}, rpLast[3] = {0, 0, 0};
bool     dispPaging = false;
uint32_t dispLast = 0;
uint16_t calBits = 0;
uint8_t  calModeSel = 0;              // v14.1: 0 HAND, 1 AUTO, 2 BACK
uint16_t calCntHist[N_SENS + 1];      // v6: how often the sweep lit exactly k sensors
uint8_t  calLive = 0, calGoodLive = 0;
uint16_t calSecLeft = 60;
int16_t  testVal = 0;                 // v6: last value measured by menu > TEST

bool     isDry = true;
uint8_t  junctionCount = 0;
uint16_t nodeCount = 0;
bool     mismatchFlag = false;
uint32_t runStartMs = 0, runFinalMs = 0;
char     path[RAW_MAX];
uint8_t  pathLen = 0;
char     pathKind = '-';             // C = compressed turn-string, G = graph plan, R = raw route
uint8_t  replayIdx = 0;
uint8_t  pathLenAtEnd = 0;           // v3: length of the route that actually reached END
bool     escapeFlag = false;
char     forbidTok = 0;
bool     rawOverflow = false;
bool     nodeArmed = true, quietFlag = false;
uint32_t quietSince = 0, rearmAt = 0;
int16_t  prevErr = 0;
int16_t  curSpeed = 80;
uint32_t cleanSince = 0;
int32_t  yawAcc = 0, yawLp = 0, y90 = 50000;   // v18: heading from the wheel differential (pwm*ms), y90 = one right angle
uint32_t yawT = 0;

// ---- graph state (planner 1)
GNode    g[MAX_NODES];
uint8_t  nNodes = 0;
uint16_t nodesEver = 1;                // nodes EVER created; pruning hides this from nNodes
uint16_t fallbackSeed = 1;             // v12: LCG state for the randomised fallback
bool     graphBad = false, graphAmbig = false;
bool     armNow = false;               // detector stays live right after the END back-out turn
uint16_t decCount = 0;                 // v19: dry-run junction decisions so far (RAND fallback)
bool     exploreMore = false;          // opt-in: keep exploring useful frontiers after first END contact
int8_t   endNode = -1;
uint8_t  graphWhy = 0;                 // 1 exit-mask mismatch, 2 back-dir mismatch, 3 node overflow
uint8_t  gHead = 0;
int16_t  gX = 0, gY = 0;
uint32_t legAcc = 0;
uint32_t accScale = 130;               // 4mm-units per (PWM*ms) in Q16, from CREEP mm / (creep speed * NODE creep)
uint16_t pendLen = 0;
uint16_t nodePassCost = NODE_PASS_COST; // v4: planner cost of passing a junction, derived from timings
int8_t   pendFrom = 0, curNode = 0;
uint8_t  pendDir = 0, pendCorners = 0;
const int8_t DXd[4] = {0, 1, 0, -1};
const int8_t DYd[4] = {1, 0, -1, 0};

// ============================================================================
// 4. HELPERS
// ============================================================================
static inline uint8_t popcount16(uint16_t v) { uint8_t c = 0; while (v) { v &= (v - 1); c++; } return c; }
// v4: free SRAM between the top of the heap and the current stack pointer
static int freeRam() {
  extern int __heap_start, *__brkval;
  int here;
  return (int)&here - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

void selectChannel(uint8_t ch) {   // S0=D4(PD4) S1=D7(PD7) S2=D8(PB0) S3=D12(PB4): direct port writes, ~1 us
  PORTD = (PORTD & ~((1 << 4) | (1 << 7))) | ((ch & 1) ? (1 << 4) : 0) | ((ch & 2) ? (1 << 7) : 0);
  PORTB = (PORTB & ~((1 << 0) | (1 << 4))) | ((ch & 4) ? (1 << 0) : 0) | ((ch & 8) ? (1 << 4) : 0);
}
void setEndLed(bool on) {
  endLedOn = on;
  digitalWrite(END_LED_PIN, on ? HIGH : LOW);
  digitalWrite(led, on ? HIGH : LOW);
}
static inline uint8_t btnId(uint8_t pin) { return (pin == BUTTON_UP_PIN) ? 0 : (pin == BUTTON_SELECT_PIN) ? 1 : 2; }
bool pressedEdge(uint8_t pin) {
  uint8_t id = btnId(pin);
  bool down = (digitalRead(pin) == LOW);
  uint32_t now = millis();
  if (down && !btnPrev[id] && (now - btnT[id] > 40)) { btnPrev[id] = true; btnT[id] = now; return true; }
  if (!down && btnPrev[id] && (now - btnT[id] > 40)) { btnPrev[id] = false; btnT[id] = now; }
  return false;
}
bool repeatPress(uint8_t pin) {            // press + auto-repeat while held (settings edit)
  uint8_t id = btnId(pin);
  bool down = (digitalRead(pin) == LOW);
  uint32_t now = millis();
  if (down) {
    if (!rpOn[id]) { rpOn[id] = true; rpT[id] = now; rpLast[id] = now; return true; }
    if (now - rpT[id] > 450 && now - rpLast[id] > 90) { rpLast[id] = now; return true; }
  } else rpOn[id] = false;
  return false;
}
bool abortHeld() {
  static uint32_t t0 = 0;
  if (digitalRead(BUTTON_SELECT_PIN) == LOW) {
    if (t0 == 0) t0 = millis() | 1;
    else if (millis() - t0 > ABORT_HOLD_MS) { t0 = 0; return true; }
  } else t0 = 0;
  return false;
}

// ---- settings
void resetCfg() { for (uint8_t i = 0; i < N_CFG; i++) cfg[i] = (int16_t)pgm_read_word(&CFG_DEF[i]); }
void saveCfg() {
  CfgData cd; cd.magic = EE_CFG_MAGIC; cd.n = N_CFG;
  for (uint8_t i = 0; i < N_CFG; i++) cd.v[i] = cfg[i];
  EEPROM.put(EE_CFG_ADDR, cd);
}
void loadCfg() {
  CfgData cd; EEPROM.get(EE_CFG_ADDR, cd);
  resetCfg();
  if (cd.magic == EE_CFG_MAGIC && cd.n == N_CFG) {
    for (uint8_t i = 0; i < N_CFG; i++) {
      int16_t lo = (int16_t)pgm_read_word(&CFG_MIN[i]), hi = (int16_t)pgm_read_word(&CFG_MAX[i]);
      int16_t v = cd.v[i];
      cfg[i] = (v < lo) ? lo : (v > hi) ? hi : v;
    }
  }
}

// ============================================================================
// 5. MOTORS
// ============================================================================
static void driveOne(uint8_t fwd, uint8_t bwd, uint8_t pwm, int16_t v) {
  if (v > 0)      { digitalWrite(fwd, HIGH); digitalWrite(bwd, LOW); }
  else if (v < 0) { digitalWrite(fwd, LOW);  digitalWrite(bwd, HIGH); v = -v; }
  else            { digitalWrite(fwd, LOW);  digitalWrite(bwd, LOW); }
  if (v > 255) v = 255;
  analogWrite(pwm, v);
}
void setMotors(int16_t l, int16_t r) {
  driveOne(left_motor_forward,  left_motor_backward,  left_motor_speed,  l);
  driveOne(right_motor_forward, right_motor_backward, right_motor_speed, r);
}
void motorsStop() { setMotors(0, 0); }
void motorsShortBrake() {
  digitalWrite(left_motor_forward, HIGH);  digitalWrite(left_motor_backward, HIGH);
  digitalWrite(right_motor_forward, HIGH); digitalWrite(right_motor_backward, HIGH);
  analogWrite(left_motor_speed, 255);      analogWrite(right_motor_speed, 255);
}
void brakeStop(uint8_t revMs, uint8_t holdMs) {
  if (revMs) { setMotors(-BRAKE_REV_PWM, -BRAKE_REV_PWM); delay(revMs); }
  motorsShortBrake(); delay(holdMs); motorsStop();
}

// ============================================================================
// 6. SENSING
// ============================================================================
void computeScales() {
  goodMask = 0;
  for (uint8_t i = 0; i < N_SENS; i++) {
    uint16_t span = (maxV[i] > minV[i]) ? (maxV[i] - minV[i]) : 0;
    if (span >= CAL_MIN_SPAN) { goodMask |= (1u << i); scl[i] = (uint16_t)(65280UL / span); }
    else scl[i] = 0;
    actThr[i] = (i <= 2 || i >= 11) ? WING_ACTIVE_NORM : ACTIVE_NORM;
  }
  goodCnt = popcount16(goodMask);
  int8_t e = (int8_t)goodCnt - 1;
  if (e < 8) e = 8;
  if (e > 13) e = 13;
  endMinActive = (uint8_t)e;
}
uint8_t normOf(uint8_t i, uint16_t v) {
  if (!(goodMask & (1u << i))) return 0;
  uint16_t d;
  if (whiteHigh) d = (v > minV[i]) ? (v - minV[i]) : 0;
  else           d = (maxV[i] > v) ? (maxV[i] - v) : 0;
  uint32_t n = ((uint32_t)d * scl[i]) >> 8;
  return (n > 255) ? 255 : (uint8_t)n;
}
// v15: sweep exactly as the 1.3 demo does it: point the mux, let it settle, then convert.
static inline void adcStart() { ADCSRA |= (1 << ADSC); }
static inline uint16_t adcResult() { while (ADCSRA & (1 << ADSC)) { } return ADC; }
void sampleAll(uint16_t *dst) {
  ADMUX = ADMUX_SIG;
  for (uint8_t i = 0; i < N_SENS; i++) {
    selectChannel(i);
    delayMicroseconds(MUX_SETTLE_US);
    adcStart();
    dst[i] = adcResult();
  }
}
void readRawAll() { sampleAll(rawV); }
#define vbatAdj(x) (x)
static inline uint8_t med3(uint8_t a, uint8_t b, uint8_t c) {
  if (a > b) { uint8_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return (a > b) ? a : b;
}
// Sensor pipeline:  raw -> per-sensor normalise -> median-of-3 in time (kills 1-2 cycle spikes/dropouts)
//                   -> hysteresis (no chatter at line edges) -> isolated-pixel removal (a real 30 mm line always
//                   lights >= 2 neighbouring sensors, a spike lights one).
void readSensors() {
  bool stale = (uint32_t)(micros() - lastReadUs) > STALE_US;
  uint16_t m = 0;
  sampleAll(rawV);                                   // v6: one pipelined sweep, then filter
  for (uint8_t i = 0; i < N_SENS; i++) {
    uint8_t n = normOf(i, rawV[i]);
    if (stale) { nH1[i] = n; nH2[i] = n; }
    uint8_t f = med3(n, nH1[i], nH2[i]);
    nH2[i] = nH1[i]; nH1[i] = n;
    norm[i] = f;
    uint8_t thr = actThr[i];
    bool on = (actMaskRaw & (1u << i)) ? (f + HYST_NORM >= thr) : (f >= thr);
    if (on) m |= (1u << i);
  }
  actMaskRaw = m;
  uint16_t c = m;
  uint16_t sig = 0;
  for (uint8_t i = 0; i < N_SENS; i++) if (norm[i] >= NOISE_NORM) sig |= (1u << i);
  uint16_t sigC = sig;
  if (refWidth >= 2) {                                   // narrower than 2 sensors -> do not despeckle
    for (uint8_t i = 0; i < N_SENS; i++) {
      uint16_t nb = ((i > 0) ? (1u << (i - 1)) : 0) | ((i < N_SENS - 1) ? (1u << (i + 1)) : 0);
      if ((m & (1u << i)) && !(m & nb)) c &= ~(1u << i);
      if ((sig & (1u << i)) && !(sig & nb)) sigC &= ~(1u << i);
    }
  }
  actMask = c; actCnt = popcount16(c); ctrCnt = popcount16(c & MASK_CENTER); noiseCnt = popcount16(sigC);
  lastReadUs = micros();
}
static inline uint16_t thick10(uint8_t cnt) { return (uint16_t)cnt * 10u / (refWidth ? refWidth : 1); }
bool isEndWide() {
  return (actCnt >= endMinActive) && ((uint16_t)actCnt * 10u >= (uint16_t)refWidth * ENDBOX_RATIO_X10);
}
int16_t linePosition() {
  int32_t num = 0; uint16_t den = 0;
  for (uint8_t i = 3; i <= 10; i++) {
    uint8_t w = (norm[i] >= NOISE_NORM) ? norm[i] : 0;
    num += (int32_t)w * (int16_t)pgm_read_word(&SENSOR_POS[i]); den += w;
  }
  if (den < 60) {
    num = 0; den = 0;
    for (uint8_t i = 0; i < N_SENS; i++) {
      uint8_t w = (norm[i] >= NOISE_NORM) ? norm[i] : 0;
      num += (int32_t)w * (int16_t)pgm_read_word(&SENSOR_POS[i]); den += w;
    }
  }
  if (den == 0) return 0;
  return (int16_t)(num / (int32_t)den);
}

// ============================================================================
// 7. EEPROM
// ============================================================================
void loadCalibration() {
  CalData cd; EEPROM.get(EE_CAL_ADDR, cd);
  if (cd.magic == EE_CAL_MAGIC) {
    whiteHigh = cd.whiteHigh; refWidth = cd.refWidth; boostMode = cd.boost ? true : false;
    for (uint8_t i = 0; i < N_SENS; i++) { minV[i] = cd.minV[i]; maxV[i] = cd.maxV[i]; }
    computeScales();
    calValid = (goodCnt >= CAL_MIN_GOOD) && refWidth >= 1 && refWidth <= 8;
  } else {
    whiteHigh = true; refWidth = 3; calValid = false;
    for (uint8_t i = 0; i < N_SENS; i++) { minV[i] = 0; maxV[i] = 1023; }
    computeScales();
  }
}
void saveCalibration() {
  CalData cd; cd.magic = EE_CAL_MAGIC; cd.whiteHigh = whiteHigh; cd.refWidth = refWidth; cd.boost = boostMode;
  for (uint8_t i = 0; i < N_SENS; i++) { cd.minV[i] = minV[i]; cd.maxV[i] = maxV[i]; }
  EEPROM.put(EE_CAL_ADDR, cd);
}
void saveBoost() { EEPROM.update(EE_CAL_ADDR + 3, boostMode ? 1 : 0); }
void savePath() {
  PathData pd; uint8_t n = (pathLen > EE_PATH_MAX) ? EE_PATH_MAX : pathLen;
  pd.magic = EE_PATH_MAGIC; pd.len = n;
  for (uint8_t i = 0; i < EE_PATH_MAX; i++) pd.p[i] = (i < n) ? path[i] : 0;
  EEPROM.put(EE_PATH_ADDR, pd);
}
void loadPath() {
  PathData pd; EEPROM.get(EE_PATH_ADDR, pd);
  pathLen = 0;
  if (pd.magic == EE_PATH_MAGIC && pd.len <= EE_PATH_MAX) {
    for (uint8_t i = 0; i < pd.len; i++) path[i] = pd.p[i];
    pathLen = pd.len; pathKind = 'E';
  }
}

// ============================================================================
// 8. DISPLAY
// ============================================================================
#define TXT(x, y, s)  u8g.drawStrP((x), (y), U8G_PSTR(s))
// Tiny number printer: avoids dragging Print::printNumber / u8g.print() into the build.
static void num(uint8_t x, uint8_t y, long v) {
  char b[12]; char *p = b + 11; *p = 0;
  bool neg = (v < 0); unsigned long u = neg ? -(unsigned long)v : (unsigned long)v;
  do { *--p = '0' + (char)(u % 10); u /= 10; } while (u);
  if (neg) *--p = '-';
  u8g.drawStr(x, y, p);
}
static void chr(uint8_t x, uint8_t y, char c) { char b[2] = { c, 0 }; u8g.drawStr(x, y, b); }
static void bitsStr(char *b, uint16_t m) {
  for (uint8_t i = 0; i < N_SENS; i++) b[i] = (m & (1u << i)) ? '1' : '0';
  b[N_SENS] = 0;
}
static void menuRow(uint8_t i, uint8_t y, bool sel) {
  if (sel) { u8g.drawBox(0, y - 9, 128, 11); u8g.setColorIndex(0); }
  switch (i) {
    case 0: TXT(6, y, "CALIBRATE");   break;
    case 1: TXT(6, y, "DRY RUN");     break;
    case 2: TXT(6, y, "ACTUAL RUN");  break;
    case 3: if (boostMode) { TXT(6, y, "BOOST: ON"); } else { TXT(6, y, "BOOST: OFF"); } break;
    case 4: if (cfg[P_EXPLORE]) { TXT(6, y, "EXPLORE: ON"); } else { TXT(6, y, "EXPLORE: OFF"); } break;
    case 5: TXT(6, y, "SENSOR VIEW"); break;
    case 6: TXT(6, y, "SETTINGS");    break;
    default: TXT(6, y, "TEST/DEADBAND"); break;
  }
  u8g.setColorIndex(1);
}
static void drawMenu() {
  TXT(0, 9, "RoboTech Innovator");
  menuRow((menuItem + MENU_ITEMS - 1) % MENU_ITEMS, 23, false);
  menuRow(menuItem, 37, true);
  menuRow((menuItem + 1) % MENU_ITEMS, 51, false);
  if (calValid) { TXT(0, 63, "REF:"); num(24, 63, refWidth); } else { TXT(0, 63, "CAL??"); }
  TXT(54, 63, "PATH:"); num(84, 63, pathLen);
  chr(108, 63, pathKind);
}
static void drawCal1() {
  char b[N_SENS + 1];

  TXT(0, 10, "CAL 1/2 STRAIGHT");
  num(104, 10, calSecLeft); TXT(116, 10, "s");
  TXT(0, 22, "Active:"); num(48, 22, calLive);
  bitsStr(b, calBits); u8g.drawStr(0, 34, b);
  TXT(0, 46, "Centre bot on line");
  TXT(0, 58, "SEL=capture DN=exit");
}
static void drawCal2() {

  TXT(0, 9, "CAL 2/2 SWEEP L/R");
  num(104, 9, calSecLeft); TXT(116, 9, "s");
  for (uint8_t i = 0; i < N_SENS; i++) {
    uint16_t span = (maxV[i] > minV[i]) ? (maxV[i] - minV[i]) : 0;
    uint16_t h = span / 20; if (h > 34) h = 34;
    uint8_t x = i * 9;
    if (span >= CAL_MIN_SPAN) u8g.drawBox(x, 48 - h, 7, h > 0 ? h : 1);
    else u8g.drawFrame(x, 46, 7, 2);
  }
  TXT(0, 62, "Good:"); num(32, 62, calGoodLive); TXT(46, 62, "/14 SEL=lock");
}
static void drawCalMode() {
  TXT(0, 10, "CALIBRATE MODE");
  TXT(12, 24, "HAND (manual)");
  TXT(12, 36, "AUTO (sweep)");
  TXT(12, 48, "BACK");
  chr(0, 24 + 12 * calModeSel, '>');
  TXT(0, 62, "On line! U/D S=go");
}
static void drawRun() {
  char b[N_SENS + 1];

  if (isDry) { TXT(0, 9, "DRY"); } else { TXT(0, 9, "ACT"); }
  if (boostMode) { TXT(40, 9, "BOOST ON"); } else { TXT(40, 9, "BOOST OFF"); }
  TXT(0, 21, "J:"); num(12, 21, junctionCount);
  TXT(42, 21, "G:"); num(54, 21, nNodes);
  uint32_t el = millis() - runStartMs;
  uint32_t lim = isDry ? DRY_TIME_LIMIT_MS : ACT_TIME_LIMIT_MS;
  TXT(84, 21, "L:"); num(96, 21, (el >= lim) ? 0 : (long)((lim - el) / 1000UL));
  TXT(0, 33, "REF:"); num(24, 33, refWidth);
  TXT(48, 33, "ACT:"); num(72, 33, actCnt);
  if (mismatchFlag) { TXT(96, 33, "MISM"); }
  bitsStr(b, actMask); u8g.drawStr(0, 46, b);
  if (endLedOn) { TXT(0, 60, "END: REACHED  LED ON"); }
  else { TXT(0, 60, "END: --"); }
}
static void drawDone() {

  TXT(4, 14, "END REACHED!");

  TXT(0, 27, "RED LED ON  t="); num(86, 27, (long)(runFinalMs / 1000UL)); TXT(104, 27, "s");
  if (isDry) { TXT(0, 39, "DRY DONE path:"); } else { TXT(0, 39, "ACT DONE path:"); }
  num(88, 39, pathLen); chr(106, 39, pathKind);
  char b[22]; uint8_t n = (pathLen > 20) ? 20 : pathLen;
  for (uint8_t i = 0; i < n; i++) b[i] = path[i];
  b[n] = 0; u8g.drawStr(0, 51, b);
  TXT(0, 62, "SEL = menu");
}
static void drawView() {
  char b[N_SENS + 1];

  TXT(0, 10, "SENSOR VIEW");
  bitsStr(b, actMask); u8g.drawStr(0, 28, b);

  TXT(0, 40, "Act:"); num(30, 40, actCnt); TXT(54, 40, "Ctr:"); num(84, 40, ctrCnt);
  TXT(0, 51, "REF:"); num(30, 51, refWidth); TXT(54, 51, "Good:"); num(90, 51, goodCnt);
  TXT(0, 62, "exit  RAM:"); num(62, 62, freeRam());
}
static void setRow(uint8_t i, uint8_t y, bool sel) {
  if (sel) { u8g.drawBox(0, y - 9, 128, 11); u8g.setColorIndex(0); }
  if (i == N_CFG) { TXT(0, y, "SAVE & EXIT"); }
  else { char nm[14]; strcpy_P(nm, CFG_NAME[i]); u8g.drawStr(0, y, nm); num(96, y, cfg[i]); }
  u8g.setColorIndex(1);
}
static uint8_t cfgNext(uint8_t i) { i = (i + 1) % (N_CFG + 1); if (i == P_CAL_AUTO) i = (i + 1) % (N_CFG + 1); return i; }
static uint8_t cfgPrev(uint8_t i) { i = (i + N_CFG) % (N_CFG + 1); if (i == P_CAL_AUTO) i = (i + N_CFG) % (N_CFG + 1); return i; }
static void drawSet() {
  if (setEdit) { TXT(0, 9, "EDIT U+ D- S=ok"); } else { TXT(0, 9, "U/D scroll S=edit"); }
  setRow(cfgPrev(cfgSel), 24, false);
  setRow(cfgSel, 40, true);
  setRow(cfgNext(cfgSel), 56, false);
}
static void drawMsg() {

  switch (msgId) {
    case MSG_CAL_OK:     TXT(8, 28, "CAL LOCKED");  TXT(8, 44, "Saved to EEPROM"); break;
    case MSG_CAL_BAD:    TXT(8, 28, "CAL BAD!");  TXT(8, 44, "Check sensors/line"); break;
    case MSG_CAL_CANCEL: TXT(8, 28, "CAL CANCEL");  TXT(8, 44, "Old data restored"); break;
    case MSG_NO_CAL:     TXT(8, 28, "CALIBRATE!");  TXT(8, 44, "No valid calibration"); break;
    case MSG_NO_PATH:    TXT(8, 28, "NO PATH");  TXT(8, 44, "Do a DRY RUN first"); break;
    case MSG_TURN_FAIL:  TXT(8, 28, "TURN FAIL");  TXT(8, 44, "Line not re-acquired"); break;
    case MSG_ABORT:      TXT(8, 28, "ABORTED");    break;
    case MSG_SAVED:      TXT(8, 28, "SAVED");      break;
    case MSG_DEADB:      TXT(8, 28, "DEADBAND"); num(80, 28, testVal);
                         TXT(8, 44, "saved - now CREEP mm"); break;
    case MSG_STARTING:   TXT(8, 28, "STARTING...");  TXT(8, 44, "Hands off the bot"); break;
    default: break;
  }
}
void drawScreen() {
  u8g.setFont(u8g_font_6x10r);         // the only font used anywhere, set once per frame. "r" = ASCII 32..127 only (889 B vs 1866 B), same glyphs
  switch (scr) {
    case SCR_MENU: drawMenu(); break;
    case SCR_CAL1: drawCal1(); break;
    case SCR_CAL2: drawCal2(); break;
    case SCR_RUN:  drawRun();  break;
    case SCR_DONE: drawDone(); break;
    case SCR_VIEW: drawView(); break;
    case SCR_MSG:  drawMsg();  break;
    case SCR_SET:  drawSet();  break;
    case SCR_CALMODE: drawCalMode(); break;
  }
}
void displayService() {
  if (!dispPaging) {
    if (millis() - dispLast < DISPLAY_PERIOD_MS) return;
    dispLast = millis(); u8g.firstPage(); dispPaging = true;
  }
  drawScreen();
  dispPaging = u8g.nextPage();
}
void displayBlocking() {
  dispPaging = false; u8g.firstPage();
  do { drawScreen(); } while (u8g.nextPage());
  dispLast = millis();
}
void showMsg(MsgId id, uint16_t ms) { msgId = id; scr = SCR_MSG; displayBlocking(); delay(ms); }

// ============================================================================
// 9. TAHMID CALIBRATION
// ============================================================================
static bool polarityGuess() {
  if (FORCE_POLARITY >= 0) return FORCE_POLARITY ? true : false;
  uint16_t c = ((uint16_t)rawV[5] + rawV[6] + rawV[7] + rawV[8]) / 4;
  uint16_t o = ((uint16_t)rawV[0] + rawV[1] + rawV[12] + rawV[13]) / 4;
  return c >= o;                 // line reads higher than the background?
}
// one calibration sweep sample: average CAL_SWEEP_AVG reads, update per-sensor min/max
static void calSweepSample() {
  uint16_t acc[N_SENS];
  for (uint8_t i = 0; i < N_SENS; i++) acc[i] = 0;
  for (uint8_t k = 0; k < CAL_SWEEP_AVG; k++) { readRawAll(); for (uint8_t i = 0; i < N_SENS; i++) acc[i] += rawV[i]; }
  calGoodLive = 0;
  for (uint8_t i = 0; i < N_SENS; i++) {
    rawV[i] = acc[i] / CAL_SWEEP_AVG;
    if (rawV[i] < minV[i]) minV[i] = rawV[i];
    if (rawV[i] > maxV[i]) maxV[i] = rawV[i];
    if ((maxV[i] - minV[i]) >= CAL_MIN_SPAN) calGoodLive++;
  }
  // v6: tally how many sensors the line lights at this point of the sweep.  Only once the spans
  // are established - before that the provisional scales read every sensor as active.  refWidth
  // is then the 90th percentile of this histogram: the top 10% is thrown away because the sweep
  // is a PIVOT, so at its extremes the line crosses the array at an angle and covers more
  // sensors than it ever does while the bot is tracking straight.
  if (calGoodLive >= CAL_MIN_GOOD) {
    computeScales();
    uint8_t n = 0;
    for (uint8_t i = 0; i < N_SENS; i++) if (normOf(i, rawV[i]) >= actThr[i]) n++;
    if (n > 0 && calCntHist[n] < 0xFFFF) calCntHist[n]++;
  }
}
static inline uint16_t absDiff(uint16_t a, uint16_t b) { return (a > b) ? (a - b) : (b - a); }
// v14.1: AUTO calibration = the 14_Channel_Carrier v1.3 calibrateSensor() sweep, unchanged in shape:
// four timed pivots (left, right, right, left) at half speed, each followed by a short counter-nudge
// and a 200 ms pause, min/max tracked per sensor the whole way.  Speed = ACT speed x 0.5 (v1.3 base_speed*0.5),
// capped at CAL_SWEEP_PWM_MAX.  Returns false if DOWN was pressed.
static bool autoSweep() {
  int16_t sp = cfg[P_ACT_SPD] / 2;
  if (sp > CAL_SWEEP_PWM_MAX) sp = CAL_SWEEP_PWM_MAX;
  for (uint8_t step = 0; step < 4; step++) {
    int8_t dir = (step == 1 || step == 2) ? 1 : -1;
    setMotors(dir * sp, -dir * sp);
    uint32_t t0 = millis();
    while (millis() - t0 < CAL_AUTO_STEP_MS) {
      calSweepSample();
      if (pressedEdge(BUTTON_DOWN_PIN)) { motorsStop(); return false; }
    }
    setMotors(-dir * sp, dir * sp); delay(30);       // v1.3 nudge
    motorsStop(); delay(200);
  }
  return true;
}

bool runTahmidCalibration(bool autoMode) {
  uint32_t t0 = millis(), tDraw = 0;
  setEndLed(false);
  scr = SCR_CAL1;
  if (!autoMode) for (;;) {                              // HAND: wait for SELECT.  AUTO skips this, bot must already be on the line
    readRawAll();
    uint16_t lo = 1023, hi = 0;
    for (uint8_t i = 0; i < N_SENS; i++) { if (rawV[i] < lo) lo = rawV[i]; if (rawV[i] > hi) hi = rawV[i]; }
    uint16_t mid = (lo + hi) / 2;
    bool wh = polarityGuess();
    calBits = 0;
    for (uint8_t i = 0; i < N_SENS; i++) if (wh ? (rawV[i] > mid) : (rawV[i] < mid)) calBits |= (1u << i);
    if ((hi - lo) < CAL_MIN_SPAN) calBits = 0;
    calLive = popcount16(calBits);
    uint32_t el = millis() - t0;
    calSecLeft = (el >= CAL_WINDOW_MS) ? 0 : (uint16_t)((CAL_WINDOW_MS - el) / 1000UL);
    if (millis() - tDraw > DISPLAY_PERIOD_MS) { tDraw = millis(); displayBlocking(); }
    digitalWrite(led, (millis() / 250) & 1);
    if (pressedEdge(BUTTON_SELECT_PIN) && calLive > 0) break;
    if (pressedEdge(BUTTON_DOWN_PIN) || el >= CAL_WINDOW_MS) { digitalWrite(led, LOW); showMsg(MSG_CAL_CANCEL, 800); return false; }
  }
  if (autoMode) delay(1000);                            // v14.1: let go of the bot before it moves
  uint16_t sum[N_SENS];
  for (uint8_t i = 0; i < N_SENS; i++) sum[i] = 0;
  for (uint8_t s = 0; s < CAL_SAMPLES; s++) {
    readRawAll();
    for (uint8_t i = 0; i < N_SENS; i++) sum[i] += rawV[i];
    delay(2);
  }
  for (uint8_t i = 0; i < N_SENS; i++) { baseV[i] = sum[i] / CAL_SAMPLES; rawV[i] = baseV[i]; }
  whiteHigh = polarityGuess();          // v6: tested a per-sensor sweep vote instead - it was WORSE
                                        // (see the header note), so this stays exactly as it was.
  for (uint8_t i = 0; i < N_SENS; i++) { minV[i] = baseV[i]; maxV[i] = baseV[i]; }
  memset(calCntHist, 0, sizeof(calCntHist));          // v6
  scr = SCR_CAL2;
  bool autoDone = !autoMode, swept = false;
  for (;;) {
    if (!autoDone) {                                    // AUTO: operator hands off, bot sweeps by itself
      displayBlocking();
      bool ok = autoSweep(); autoDone = true; swept = true;
      if (!ok || calGoodLive < CAL_MIN_GOOD) { loadCalibration(); digitalWrite(led, LOW); showMsg(ok ? MSG_CAL_BAD : MSG_CAL_CANCEL, 1000); return false; }
    }
    else calSweepSample();
    uint32_t el = millis() - t0;
    calSecLeft = (el >= CAL_WINDOW_MS) ? 0 : (uint16_t)((CAL_WINDOW_MS - el) / 1000UL);
    if (millis() - tDraw > DISPLAY_PERIOD_MS) { tDraw = millis(); displayBlocking(); }
    digitalWrite(led, (millis() / 120) & 1);
    if ((pressedEdge(BUTTON_SELECT_PIN) || swept) && calGoodLive >= CAL_MIN_GOOD) break;   // auto mode locks by itself
    if (el >= CAL_WINDOW_MS) { if (calGoodLive >= CAL_MIN_GOOD) break; loadCalibration(); digitalWrite(led, LOW); showMsg(MSG_CAL_CANCEL, 800); return false; }
    if (pressedEdge(BUTTON_DOWN_PIN)) { loadCalibration(); digitalWrite(led, LOW); showMsg(MSG_CAL_CANCEL, 800); return false; }
  }
  digitalWrite(led, LOW);
  computeScales();
  // v6: refWidth comes from the SWEEP HISTOGRAM, not from one snapshot.  See calSweepSample().
  // The 90th percentile is the widest a NORMAL line ever reads, which is exactly what thick10()
  // must divide by.  Measured on a synthetic array with +-35% gain and 0..250 LSB offset spread
  // and +-12 mm operator centring error: the old snapshot gave 2..4 for one 30 mm line and a
  // 1.1% false wide-cue rate on open track (35% on a 16 mm line); this gives 3 every time and
  // 0.00% at every line width tried.  Falls back to the snapshot if the sweep was too short.
  uint8_t rw = 0;
  { uint32_t tot = 0;
    for (uint8_t k = 1; k <= N_SENS; k++) tot += calCntHist[k];
    if (tot >= 20) {
      uint32_t cut = tot / 10, acc = 0;
      for (uint8_t k = N_SENS; k >= 1; k--) { acc += calCntHist[k]; if (acc > cut) { rw = k; break; } }
    }
  }
  if (rw == 0) { for (uint8_t i = 0; i < N_SENS; i++) if (normOf(i, baseV[i]) >= actThr[i]) rw++; }
  refWidth = rw;
  calValid = (goodCnt >= CAL_MIN_GOOD) && refWidth >= 1 && refWidth <= 8;
  saveCalibration();
  showMsg(calValid ? MSG_CAL_OK : MSG_CAL_BAD, 1200);
  return calValid;
}

// ============================================================================
// 10. TURN-STRING LOGGER (planner 0 compression  +  raw route for planner 1)
// ============================================================================
static uint16_t angleOf(char t) {
  switch (t) { case 'L': return 270; case 'R': return 90; case 'B': case 'U': return 180; default: return 0; }
}
static char turnSum(char a, char b, char c) {
  uint16_t s = (angleOf(a) + angleOf(b) + angleOf(c)) % 360;
  switch (s) { case 90: return 'R'; case 180: return 'B'; case 270: return 'L'; default: return 'S'; }
}
static void simplifyTail() {
  while (pathLen >= 3 && path[pathLen - 2] == 'B') {
    char z = turnSum(path[pathLen - 3], 'B', path[pathLen - 1]);
    pathLen -= 2; path[pathLen - 1] = z;
  }
}
void compressPath() {
  bool changed;
  do {
    changed = false;
    for (uint8_t i = 1; (uint8_t)(i + 1) < pathLen; i++) {
      if (path[i] == 'B') {
        path[i - 1] = turnSum(path[i - 1], 'B', path[i + 1]);
        for (uint8_t k = i; (uint8_t)(k + 2) < pathLen; k++) path[k] = path[k + 2];
        pathLen -= 2; changed = true; break;
      }
    }
  } while (changed);
}
static uint8_t loopPeriod() {                    // last 2p tokens = two identical blocks (a lap driven twice)
  for (uint8_t p = LOOP_MIN_PERIOD; p <= LOOP_MAX_PERIOD; p++) {
    if (pathLen < 2 * p) break;
    bool same = true; uint8_t turns = 0;
    for (uint8_t j = 0; j < p; j++) {
      char a = path[pathLen - 1 - j], b = path[pathLen - 1 - j - p];
      if (a != b || a == 'B' || a == 'U') { same = false; break; }
      if (a == 'L' || a == 'R') turns++;
    }
    if (same && turns >= 2) return p;
  }
  return 0;
}
void logToken(char t) {
  // v3: once we are exploring PAST the end box the raw log is no longer the route home -
  // the graph is.  Freezing it keeps a known-good fallback and stops RAW_MAX overflowing.
  if (exploreMore) return;
  if (pathLen >= RAW_MAX) { rawOverflow = true; return; }
  path[pathLen++] = t;
  if (cfg[P_PLANNER] == 0 || graphBad) {         // planner 0, or graph unusable: online simplification + loop guard
    simplifyTail();
    if (t != 'B' && t != 'U') {
      uint8_t p = loopPeriod();
      if (p) { forbidTok = path[pathLen - 2 * p]; pathLen -= 2 * p; escapeFlag = true; }
    }
  }
}
static bool exitAvail(char t, const Exits &e) {
  return (t == 'B') || (t == 'U') || (t == 'L' && e.L) || (t == 'S' && e.S) || (t == 'R' && e.R);
}
static const char FALLBACK_ORDER[6][4] PROGMEM = { "LSR", "LRS", "SLR", "SRL", "RLS", "RSL" };
static char pickExit(const Exits &e, bool useEscape) {
  uint8_t nAvail = (e.L ? 1 : 0) + (e.S ? 1 : 0) + (e.R ? 1 : 0);
  const char *order = cfg[P_PRIO] ? "RSL" : "LSR";
  char shuf[4];
  // v12: once the map is gone a FIXED hand rule is all that is left, and a fixed hand rule is
  //      precisely what makes a wall-follower circle forever in a maze with loops - the walk
  //      is periodic, so it can never escape.  Shuffling the priority breaks the periodicity.
  //      Every dry-run timeout measured was this exact failure.
  // v14: ALSO after the replayed plan has failed once.  A plan that has gone wrong leaves the
  //      bot hand-ruling its way to the box, and a FIXED hand rule cycles in a looped arena -
  //      that was the whole of the 5% of runs that never finished.
  if (cfg[P_RANDAFTER] && (graphBad || mismatchFlag || (isDry && decCount > (uint16_t)cfg[P_RANDAFTER]))) {   // v19: RAND 0 = OFF
    fallbackSeed = (uint16_t)(fallbackSeed * 25173u + 13849u);
    strcpy_P(shuf, FALLBACK_ORDER[(fallbackSeed >> 8) % 6]);
    order = shuf;
  }
  for (uint8_t k = 0; k < 3; k++) {
    char t = order[k];
    if (!exitAvail(t, e)) continue;
    if (useEscape && escapeFlag && nAvail > 1 && t == forbidTok) continue;
    return t;
  }
  return 'B';
}

// ============================================================================
// 11. JUNCTION GRAPH  (planner 1)
// ============================================================================
static inline uint8_t nodeKind(uint8_t v) { return g[v].mask >> 4; }
static inline uint8_t getBk(uint8_t v, uint8_t d) { return (g[v].bk >> (2 * d)) & 3; }
static inline uint8_t getCr(uint8_t v, uint8_t d) { return (g[v].cr >> (2 * d)) & 3; }
static inline void setBk(uint8_t v, uint8_t d, uint8_t val) { g[v].bk = (g[v].bk & ~(3 << (2 * d))) | (val << (2 * d)); }
static inline void setCr(uint8_t v, uint8_t d, uint8_t val) { g[v].cr = (g[v].cr & ~(3 << (2 * d))) | (val << (2 * d)); }
static inline uint8_t absDir(char t) { return (gHead + (t == 'L' ? 3 : t == 'R' ? 1 : t == 'B' ? 2 : 0)) & 3; }
static char relTok(uint8_t d) {
  switch ((d - gHead) & 3) { case 0: return 'S'; case 1: return 'R'; case 2: return 'B'; default: return 'L'; }
}

static void graphInit() {
  memset(g, 0, sizeof(g));
  nNodes = 1;
  g[0].x = 0; g[0].y = 0; g[0].mask = (K_START << 4) | 1;
  for (uint8_t d = 0; d < 4; d++) g[0].to[d] = (d == 0) ? -1 : -2;
  gHead = 0; gX = 0; gY = 0; legAcc = 0; pendLen = 0; pendCorners = 0;
  nodePassCost = NODE_PASS_COST;
  { int32_t cs = (int32_t)cfg[P_CREEP_PWM] - cfg[P_DEADB]; if (cs < 1) cs = 1;
    accScale = ((uint32_t)cfg[P_CREEP_MM] << 16) / ((uint32_t)MM_PER_UNIT * (uint32_t)cs * (uint32_t)cfg[P_NODE_CREEP]);
    if (accScale < 1) accScale = 1; }
  pendFrom = 0; pendDir = 0; curNode = 0; graphBad = false; graphAmbig = false; graphWhy = 0;
  nodesEver = 1;
}
static void graphFlushLeg() {
  uint32_t uu = (legAcc * accScale) >> 16;
  if (uu > 4000) uu = 4000;
  uint16_t u = (uint16_t)uu;
  legAcc -= (((uint32_t)u << 16) / accScale);
  gX += DXd[gHead] * (int16_t)u; gY += DYd[gHead] * (int16_t)u;
  pendLen += u;
}
static void graphTurnHeading(char t) {
  if (t == 'L') gHead = (gHead + 3) & 3;
  else if (t == 'R') gHead = (gHead + 1) & 3;
  else if (t == 'B') gHead = (gHead + 2) & 3;
}
static void graphCorner(char t) { graphFlushLeg(); graphTurnHeading(t); if (pendCorners < 3) pendCorners++; }
static void graphBeginEdge(int8_t v, uint8_t dir) {
  pendFrom = v; pendDir = dir; pendLen = 0; pendCorners = 0; legAcc = 0; gHead = dir; curNode = v;
}
static int8_t newNode(uint8_t mask4, uint8_t kind) {
  if (nNodes >= MAX_NODES) { graphBad = true; graphWhy = 3; return -1; }
  nodesEver++;
  GNode &n = g[nNodes];
  memset(&n, 0, sizeof(n));
  n.x = gX; n.y = gY; n.mask = (kind << 4) | mask4;
  for (uint8_t d = 0; d < 4; d++) n.to[d] = (mask4 & (1 << d)) ? -1 : -2;
  return (int8_t)(nNodes++);
}
static void linkEdge(int8_t u, uint8_t du, int8_t v, uint8_t dv, uint16_t len, uint8_t crn) {
  uint8_t L = (len > 255) ? 255 : (uint8_t)len;
  if (L == 0) L = 1;
  g[u].to[du] = v; g[u].len[du] = L; setBk(u, du, dv); setCr(u, du, crn);
  g[v].to[dv] = u; g[v].len[dv] = L; setBk(v, dv, du); setCr(v, dv, crn);
}
// cheapest known-graph distance from src to every node (edge lengths)
static void graphDistFrom(uint8_t src, uint16_t *dist) {
  uint8_t done[BS_BYTES]; memset(done, 0, sizeof(done));
  for (uint8_t i = 0; i < nNodes; i++) dist[i] = 0xFFFF;
  dist[src] = 0;
  for (;;) {
    int8_t u = -1; uint16_t bd = 0xFFFF;
    for (uint8_t i = 0; i < nNodes; i++) if (!bsGet(done, i) && dist[i] < bd) { bd = dist[i]; u = (int8_t)i; }
    if (u < 0) return;
    bsSet(done, (uint8_t)u);
    for (uint8_t d = 0; d < 4; d++) {
      int8_t w = g[u].to[d];
      if (w < 0) continue;
      uint16_t c = bd + g[u].len[d];
      if (c < dist[w]) dist[w] = c;
    }
  }
}
// arrival at a node after a leg. kind = K_JUNC / K_DEAD / K_END.  Returns node id (or -1).
static int8_t graphArrive(uint8_t kind, uint8_t mask4) {
  graphFlushLeg();
  uint8_t b = (gHead + 2) & 3;
  int8_t known = g[pendFrom].to[pendDir];
  int8_t v = -1;
  bool useKnown = (known >= 0);
  if (useKnown) {                                     // identity comes from the graph
    v = known;
    // v11: we have just walked back out of a dead end.  It is never a routing node and never
    //      holds a frontier, so hand its slot back: mark the parent's exit "leads nowhere"
    //      (-2, already understood everywhere) and drop the node.  It is always the most
    //      recently allocated one, because nothing can be created between going in and out.
    if (nodeKind((uint8_t)pendFrom) == K_DEAD && pendFrom == (int8_t)(nNodes - 1) && !graphBad) {
      uint8_t pd = getBk((uint8_t)pendFrom, pendDir);
      if (g[v].to[pd] == pendFrom) { g[v].to[pd] = -2; nNodes--; }
    }
    if (nodeKind(v) == K_START) {                      // v4: the start stub was never scanned, so learn
      uint8_t cur = g[v].mask & 15, add = (uint8_t)(mask4 & ~cur);   // its real exits instead of
      if (add) {                                       // condemning the whole graph
        g[v].mask |= add;
        for (uint8_t d = 0; d < 4; d++) if ((add & (1 << d)) && g[v].to[d] == -2) g[v].to[d] = -1;
      }
    }
    // v10: the map and the junction in front of us disagree.  The link that brought us here
    //      was a metric guess, so disbelieve THAT rather than the whole map: drop the link and
    //      fall through to allocate a fresh node for wherever we actually are.
    else if ((g[v].mask & 15) != mask4) {
      if (cfg[P_SPLIT]) {                              // v13: disbelieve the guess (v10..v12)
        uint8_t pb = getBk((uint8_t)pendFrom, pendDir);
        if (g[v].to[pb] == pendFrom) g[v].to[pb] = -1;
        g[pendFrom].to[pendDir] = -1;
        useKnown = false; v = -1;
      } else { graphBad = true; graphWhy = 1; }        // v13 default: disbelieve the map (v9)
    }
    else if (getBk(pendFrom, pendDir) != b) {
      if (cfg[P_SPLIT]) { g[pendFrom].to[pendDir] = -1; useKnown = false; v = -1; }
      else { graphBad = true; graphWhy = 2; }
    }
    if (useKnown) { gX = g[v].x; gY = g[v].y; }
  }
  if (!useKnown) {
    if (kind == K_JUNC) {                             // try to close a loop
      uint16_t dg[MAX_NODES];
      graphDistFrom((uint8_t)pendFrom, dg);          // known-graph distance u -> every node
      uint16_t bestD = 0xFFFF, second = 0xFFFF; int8_t best = -1;
      for (uint8_t i = 1; i < nNodes; i++) {
        if (nodeKind(i) != K_JUNC) continue;
        if ((g[i].mask & 15) != mask4) continue;      // same absolute exit pattern
        if (g[i].to[b] != -1) continue;               // that exit must still be unexplored
        if ((int8_t)i == pendFrom && b == pendDir) continue;
        if (dg[i] == 0xFFFF) continue;
        // drift only accumulates around the LOOP (new edge + known path back), common-mode error cancels
        uint16_t loopLen = pendLen + dg[i];
        // v7: v6 capped this at base + 1.2 grid pitches.  Measured again under the real
        //     rulebook scoring it was worth -1.7 pts at Fig.1 density and -3.5 when dense,
        //     so the cap is gone and the tolerance is back to base + MERGE_PCT% of the loop.
        uint16_t tol = cfg[P_MERGE_BASE] / MM_PER_UNIT + (uint16_t)(((uint32_t)cfg[P_MERGE_PCT] * loopLen) / 100);
        int16_t dx = g[i].x - gX, dy = g[i].y - gY;
        uint16_t d = (uint16_t)((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy));
        if (d <= tol) {
          if (d < bestD) { second = bestD; bestD = d; best = (int8_t)i; }
          else if (d < second) second = d;
        }
      }
      if (best >= 0) {
        // v10: two candidates fit equally well.  Decline to merge - the junction becomes a
        //      duplicate, which leaves the map redundant but still valid - instead of binning
        //      it the way v3..v9 did.  Measured: graph binned 18.8% -> 2.5%, score +13.
        if (second != 0xFFFF && second < 2 * bestD + cfg[P_MERGE_BASE] / MM_PER_UNIT) {
          graphAmbig = true;
          if (!cfg[P_SPLIT]) { graphBad = true; graphWhy = 4; }   // v13: same switch
        }
        else v = best;
      }
      // ---- v8: LOOP-CLOSURE RELAXATION ------------------------------------------------
      // We have just proved that the path pendFrom -> ... -> v (through the known graph) and
      // the leg we have just driven both end at the same physical junction.  The difference
      // between where dead reckoning says we are and where v is stored IS the accumulated
      // drift around that loop.  Spread it back over the loop rather than discarding it:
      // zero correction at pendFrom (which we were anchored to), full correction at v,
      // proportional in between.  Every later merge then starts from better positions.
      if (cfg[P_RELAX] && v >= 0) {
        int16_t exx = gX - g[v].x, eyy = gY - g[v].y;
        uint16_t total = dg[v];
        if (total > 0 && (exx || eyy)) {
          int8_t cx[MAX_NODES], cy[MAX_NODES];
          uint8_t marked[BS_BYTES]; memset(marked, 0, sizeof(marked));
          for (uint8_t i = 0; i < nNodes; i++) { cx[i] = 0; cy[i] = 0; }
          // 1. along the loop: zero at the node we were anchored to, full at the node we closed onto
          uint8_t cur = (uint8_t)v, guard = 0;
          while (guard++ < MAX_NODES) {
            int32_t fx = ((int32_t)exx * dg[cur] * cfg[P_RELAX]) / ((int32_t)total * 100);
            int32_t fy = ((int32_t)eyy * dg[cur] * cfg[P_RELAX]) / ((int32_t)total * 100);
            if (fx >  127) fx =  127;
            if (fx < -127) fx = -127;
            if (fy >  127) fy =  127;
            if (fy < -127) fy = -127;
            cx[cur] = (int8_t)fx; cy[cur] = (int8_t)fy;
            bsSet(marked, cur);
            if (cur == (uint8_t)pendFrom) break;
            bool stepped = false;
            for (uint8_t d = 0; d < 4; d++) {          // one hop down the distance field
              int8_t w = g[cur].to[d];
              if (w < 0) continue;
              if ((uint16_t)(dg[w] + g[cur].len[d]) == dg[cur]) { cur = (uint8_t)w; stepped = true; break; }
            }
            if (!stepped) break;
          }
          // 2. v9: drag each branch along with the loop node it hangs off, so the WHOLE graph
          //    moves consistently instead of leaving stale islands to spoil the next merge
          bool changed = true;
          while (changed) {
            changed = false;
            for (uint8_t i = 0; i < nNodes; i++) {
              if (!bsGet(marked, i)) continue;
              for (uint8_t d = 0; d < 4; d++) {
                int8_t w = g[i].to[d];
                if (w < 0 || bsGet(marked, (uint8_t)w)) continue;
                cx[w] = cx[i]; cy[w] = cy[i];
                bsSet(marked, (uint8_t)w);
                changed = true;
              }
            }
          }
          for (uint8_t i = 0; i < nNodes; i++)
            if (bsGet(marked, i)) { g[i].x += cx[i]; g[i].y += cy[i]; }
        }
      }
    }
    bool merged = (v >= 0);
    if (!merged) { v = newNode(mask4, kind); if (v < 0) return -1; }
    linkEdge(pendFrom, pendDir, v, b, pendLen, pendCorners);
    if (merged) { gX = g[v].x; gY = g[v].y; }
  }
  curNode = v;
  return v;
}
static bool hasUnexplored(uint8_t v) {
  for (uint8_t d = 0; d < 4; d++) if (g[v].to[d] == -1) return true;
  return false;
}
// is an unexplored exit at u worth driving to?  Heuristic A*-style bound: known distance START->u plus the
// straight (Manhattan) distance u->END must beat the best known START->END length.
static bool usefulNode(uint8_t u, const uint16_t *dstart, uint16_t best) {
  if (!hasUnexplored(u)) return false;
  int16_t dx = g[u].x - g[endNode].x, dy = g[u].y - g[endNode].y;
  uint16_t lb = dstart[u] + (uint16_t)((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy));
  return (uint16_t)(lb + best / 16 + 4) < best;
}
// first exit direction on the cheapest known route from src to: mode 0 nearest node with an unexplored exit,
// mode 1 nearest USEFUL unexplored node (explore-more), mode 2 the END node.
static int8_t nearestFrontierDir(uint8_t src, uint8_t mode) {
  uint16_t dist[MAX_NODES]; uint8_t first[MAX_NODES]; uint8_t done[BS_BYTES]; memset(done, 0, sizeof(done));
  uint16_t dstart[MAX_NODES]; uint16_t best = 0xFFFF;
  if (mode == 1) { graphDistFrom(0, dstart); best = dstart[endNode]; }
  for (uint8_t i = 0; i < nNodes; i++) dist[i] = 0xFFFF;
  dist[src] = 0;
  for (;;) {
    int8_t u = -1; uint16_t bd = 0xFFFF;
    for (uint8_t i = 0; i < nNodes; i++) if (!bsGet(done, i) && dist[i] < bd) { bd = dist[i]; u = (int8_t)i; }
    if (u < 0) return -1;
    bsSet(done, (uint8_t)u);
    if (u != (int8_t)src) {
      if (mode == 0 && hasUnexplored(u)) return (int8_t)first[u];
      if (mode == 1 && usefulNode((uint8_t)u, dstart, best)) return (int8_t)first[u];
      if (mode == 2 && u == endNode) return (int8_t)first[u];
    }
    // v4: driving into the end box ENDS the dry run, so a frontier route must not pass through it
    if (u != (int8_t)src && nodeKind((uint8_t)u) == K_END) continue;
    for (uint8_t d = 0; d < 4; d++) {
      int8_t w = g[u].to[d];
      if (w < 0) continue;
      uint16_t c = bd + g[u].len[d] + 1;
      if (c < dist[w]) { dist[w] = c; first[w] = (u == (int8_t)src) ? d : first[u]; }
    }
  }
}
// dry-run decision at junction v: unexplored exits first (priority order), else go to nearest frontier
static char graphDecide(uint8_t v, const Exits &ex) {
  const char *order = cfg[P_PRIO] ? "RSL" : "LSR";
  if (exploreMore) {                                   // phase 2 after the first END contact
    // v3: stop exploring on time, OR before the node table fills (3 slots of head-room
    //     so the nodes met on the way home still fit).
    bool timeUp = ((millis() - runStartMs) / 1000UL) >= (uint32_t)cfg[P_EXPLORE_S];
    if (nodesEver + 3 >= MAX_NODES) timeUp = true;   // v11: ever-created, so pruning cannot
                                                     //      silently extend the dry run
    if (!timeUp) {
      for (uint8_t k = 0; k < 3; k++) {                // local frontier first
        char t = order[k];
        if (!exitAvail(t, ex)) continue;
        if (g[v].to[absDir(t)] == -1) return t;
      }
      // v3: ANY frontier, not only the ones that could shorten START->END.  Checkpoints are
      //     worth 25 points each and we cannot see them, so coverage is what pays.
      int8_t d1 = nearestFrontierDir(v, 0);
      if (d1 >= 0) { char t = relTok((uint8_t)d1); if (exitAvail(t, ex)) return t; }
    }
    int8_t d2 = nearestFrontierDir(v, 2);              // nothing left (or budget spent): go to END
    if (d2 >= 0) { char t = relTok((uint8_t)d2); if (exitAvail(t, ex)) return t; }
  }
  for (uint8_t k = 0; k < 3; k++) {
    char t = order[k];
    if (!exitAvail(t, ex)) continue;
    if (g[v].to[absDir(t)] == -1) return t;
  }
  int8_t d0 = nearestFrontierDir(v, 0);
  // v3: a frontier direction is only safe if this junction really has that exit; after a bad
  //     merge it may not, and pivotToLine would spin until PIVOT_TIMEOUT and abort the run.
  if (d0 >= 0) { char t = relTok((uint8_t)d0); if (exitAvail(t, ex)) return t; }
  return pickExit(ex, false);
}

// ---- planner: Dijkstra over (node, arrival direction) states ---------------
static uint16_t edgeCost(uint8_t v, uint8_t in, uint8_t d) {
  uint8_t rel = (d - ((in + 2) & 3)) & 3;            // 0 S, 1 R, 3 L
  uint8_t crn = getCr(v, d);
  uint16_t c = g[v].len[d];
  if (boostMode && crn == 0 && rel == 0) c = (uint16_t)(((uint32_t)c * cfg[P_BOOST_COST]) / 100);
  c += nodePassCost;
  if (rel != 0) c += cfg[P_TURN_COST];
  c += (uint16_t)crn * cfg[P_TURN_COST];
  return c;
}
static bool planShortest() {
  uint16_t dist[MAX_NODES * 4]; uint8_t done[(MAX_NODES * 4 + 7) / 8];
  uint8_t S = nNodes * 4;
  // v4: cost of passing a junction, in the same 4 mm units as the edge lengths.
  //     node overhead = NODE creep + brake/settle (~71 ms) + COOLDOWN, converted to
  //     distance at ACT speed through accScale - the same scale the edges were measured with.
  { int32_t sp = (int32_t)cfg[P_ACT_SPD] - cfg[P_DEADB]; if (sp < 1) sp = 1;
    uint32_t ms = (uint32_t)cfg[P_NODE_CREEP] + 83UL + (uint32_t)cfg[P_COOLDOWN];  // v5: +entry brake
    uint32_t u = (((uint32_t)sp * ms) * accScale) >> 16;
    if (u < NODE_PASS_COST) u = NODE_PASS_COST;
    if (u > 120) u = 120;        // measured: the plan stays exactly optimal up to 120, degrades past 160
    nodePassCost = (uint16_t)u; }
  for (uint8_t s = 0; s < S; s++) dist[s] = 0xFFFF;
  memset(done, 0, sizeof(done));
  dist[2] = 0;                                        // START node, heading 0 => back dir 2
  for (;;) {
    int16_t u = -1; uint16_t bd = 0xFFFF;
    for (uint8_t s = 0; s < S; s++) if (!(done[s >> 3] & (1 << (s & 7))) && dist[s] < bd) { bd = dist[s]; u = s; }
    if (u < 0) break;
    done[u >> 3] |= (1 << (u & 7));
    uint8_t v = u >> 2, in = u & 3;
    if (nodeKind(v) == K_END) continue;
    for (uint8_t d = 0; d < 4; d++) {
      if (!(g[v].mask & (1 << d)) || d == in) continue;
      int8_t w = g[v].to[d];
      if (w < 0 || nodeKind(w) == K_DEAD) continue;
      uint8_t s2 = (uint8_t)(w * 4 + getBk(v, d));
      uint16_t c = bd + edgeCost(v, in, d);
      if (c < dist[s2]) dist[s2] = c;
    }
  }
  int16_t best = -1; uint16_t bc = 0xFFFF;
  for (uint8_t s = 0; s < S; s++) if (nodeKind(s >> 2) == K_END && dist[s] < bc) { bc = dist[s]; best = s; }
  if (best < 0) return false;
  char tmp[PLAN_MAX]; uint8_t n = 0;
  int16_t s = best;
  while (s != 2) {
    bool found = false;
    for (uint8_t sp = 0; sp < S && !found; sp++) {
      if (dist[sp] == 0xFFFF) continue;
      uint8_t v = sp >> 2, in = sp & 3;
      if (nodeKind(v) == K_END) continue;
      for (uint8_t d = 0; d < 4; d++) {
        if (!(g[v].mask & (1 << d)) || d == in) continue;
        if (g[v].to[d] != (int8_t)(s >> 2) || getBk(v, d) != (s & 3)) continue;
        if ((uint16_t)(dist[sp] + edgeCost(v, in, d)) != dist[s]) continue;
        if (v != 0) {
          uint8_t rel = (d - ((in + 2) & 3)) & 3;
          if (n >= PLAN_MAX) return false;
          tmp[n++] = (rel == 0) ? 'S' : (rel == 1) ? 'R' : 'L';
        }
        s = sp; found = true; break;
      }
    }
    if (!found) return false;
  }
  for (uint8_t i = 0; i < n; i++) path[i] = tmp[n - 1 - i];
  pathLen = n;
  return true;
}

// ============================================================================
// 12. SENSOR-LOCKED PIVOT  (skip = number of side lines to ignore before locking)
// ============================================================================
bool pivotToLine(int8_t dir, bool anyLine, uint8_t skip, int16_t pwm) {
  uint32_t t0 = millis();
  uint8_t stable = 0;
  // v6: turning left swings the NEW branch in from the left of the array while the line we are
  //     LEAVING exits to the right.  So a core lock before the turn-side wing has seen anything
  //     is not the branch.  Gate on that wing, and drop the gate after a timeout so this can
  //     never hang a turn that really does see the line arrive straight in the middle.
  const uint16_t gateMask = (dir < 0) ? MASK_WING_L : MASK_WING_R;
  bool gate = false;
  setMotors(dir * pwm, -dir * pwm);
  for (;;) {                                           // leave the line under us
    readSensors();
    bool gone = anyLine ? (noiseCnt == 0) : (ctrCnt == 0);
    stable = gone ? (stable + 1) : 0;
    if (stable >= 2) break;
    if (millis() - t0 > PIVOT_LEAVE_MAX_MS) break;
  }
  stable = 0;
  for (;;) {                                           // acquire the target
    readSensors();
    if (actMask & gateMask) gate = true;
    if (!gate && (millis() - t0) > (uint32_t)PIVOT_TIMEOUT_MS * PIVOT_WING_GATE_PCT / 100) gate = true;
    bool thin = (actCnt <= (uint8_t)(refWidth + 2));          // v18: a transversal line lights the whole array
    bool got = (((actMask & MASK_CORE) != 0) && thin && (anyLine || gate));
    stable = got ? (stable + 1) : 0;
    if (stable >= PIVOT_STABLE_SAMPLES) {
      if (anyLine) {                                   // line seen by *any* sensor: finish slowly until the
        setMotors(dir * PIVOT_SLOW_PWM, -dir * PIVOT_SLOW_PWM);   // centre partition holds it (clean hand-off to PID)
        uint32_t ta = millis();
        while (millis() - ta < PIVOT_ALIGN_MS) {
          readSensors();
          if ((actMask & MASK_CENTER) != 0 && ctrCnt >= 1) break;
          if (abortHeld()) { motorsStop(); return false; }
        }
        break;
      }
      if (skip == 0) break;
      uint8_t clr = 0;                                 // a side line we must pass: wait till clear
      while (clr < 2) {
        readSensors();
        clr = ((actMask & MASK_CORE) == 0) ? (clr + 1) : 0;
        if (millis() - t0 > PIVOT_TIMEOUT_MS || abortHeld()) { motorsStop(); return false; }
      }
      skip--; stable = 0;
    }
    if (millis() - t0 > PIVOT_TIMEOUT_MS || abortHeld()) { motorsStop(); return false; }
  }
  setMotors(-dir * PIVOT_BRAKE_PWM, dir * PIVOT_BRAKE_PWM);
  delay(cfg[P_PIVBRK]);
  motorsShortBrake(); delay(PIVOT_SETTLE_MS); motorsStop();
  readSensors();
  if (noiseCnt == 0) {
    setMotors(-dir * PIVOT_SLOW_PWM, dir * PIVOT_SLOW_PWM);
    uint32_t t1 = millis();
    while (millis() - t1 < PIVOT_RECOVER_MS) { readSensors(); if (actCnt > 0) break; }
    motorsStop();
  }
  return true;
}

// v5: an overshooting creep leaves the outgoing line offset from the pivot centre, so the
// array can sweep straight past the core window.  Give the turn two more chances before
// failing the run.  No translation: after a timeout the heading is unknown.
static bool pivotRecover(int8_t dir, bool anyLine, uint8_t skip, int16_t pwm) {
  if (pivotToLine(dir, anyLine, skip, pwm)) return true;
  if (abortHeld()) return false;
  int16_t slow = (int16_t)(((int32_t)pwm * 2) / 3);
  if (slow < PIVOT_SLOW_PWM) slow = PIVOT_SLOW_PWM;
  if (pivotToLine(dir, anyLine, skip, slow)) return true;    // slower pivot = much tighter lock
  if (abortHeld()) return false;
  if (skip) return false;              // relaxing the lock here would grab the line we must skip
  return pivotToLine(dir, true, 0, slow);                    // take the line anywhere, then align
}

// ============================================================================
// 13. NODE HANDLING
// ============================================================================
Exits scanNode() {
  Exits ex = { false, false, false, false };
  // v5: the node detector fires before the approach-speed branch can act, so this can be
  //     entered at full ACT speed while the creep only commands CREEP pwm.  Shed the
  //     difference first, or the entire creep is spent coasting and the axle stops long.
  if (curSpeed - cfg[P_CREEP_PWM] >= BOOST_CUT_MIN_DROP) { motorsShortBrake(); delay(NODE_ENTRY_BRAKE_MS); }
  uint16_t latchL = 0, latchR = 0, prev = actMask;
  uint8_t  runL = 0, runR = 0, bestL = 0, bestR = 0;     // v5: sustained-wing-signal evidence
  uint8_t  midL = 0, midR = 0, midBestL = 0, midBestR = 0;   // v7: middle-bar end evidence
  uint32_t wideStart = isEndWide() ? millis() : 0;
  uint32_t t0 = millis();
  setMotors(cfg[P_CREEP_PWM], cfg[P_CREEP_PWM]);
  for (;;) {
    bool w = isEndWide();
    if (w) {
      if (!wideStart) wideStart = millis();
      if (millis() - wideStart >= (uint32_t)cfg[P_END_CONF]) { setEndLed(true); ex.endBox = true; return ex; }
    } else wideStart = 0;
    uint32_t el = millis() - t0;
    if (el >= (uint32_t)cfg[P_NODE_CREEP] && !(w && el < (uint32_t)cfg[P_NODE_CREEP] + END_EXTRA_MS)) break;
    readSensors();
    uint16_t both = prev & actMask;
    latchL |= both & MASK_WING_L; latchR |= both & MASK_WING_R;
    // v5: the core still holding the main line is what tells us a wing signal is a BRANCH
    //     and not us drifting off the line, so the run counters only advance while it does.
    if ((actMask & MASK_CORE) != 0) {
      if (actMask & MASK_WING_L) { if (runL < 255) runL++; if (runL > bestL) bestL = runL; } else runL = 0;
      if (actMask & MASK_WING_R) { if (runR < 255) runR++; if (runR > bestR) bestR = runR; } else runR = 0;
      // v7: on the umbrella array the swept-back wings meet a side branch AFTER the straight
      //     middle bar does, so the bar's end sensors are the earliest honest evidence of one.
      //     Only while the main line is genuinely centred: an off-centre line reaches those
      //     sensors by itself and would invent an exit that is not there.
      int16_t lp = linePosition();
      if (lp < 0) lp = -lp;
      if (lp <= MID_CENTER_TOL) {
        if (actMask & MASK_MIDL) { if (midL < 255) midL++; if (midL > midBestL) midBestL = midL; } else midL = 0;
        if (actMask & MASK_MIDR) { if (midR < 255) midR++; if (midR > midBestR) midBestR = midR; } else midR = 0;
      } else { midL = 0; midR = 0; }
    } else { runL = 0; runR = 0; midL = 0; midR = 0; }
    prev = actMask;
  }
  brakeStop(NODE_BRAKE_REV_MS, NODE_BRAKE_HOLD_MS);
  delay(NODE_SETTLE_MS);
  uint8_t votes = 0;
  for (uint8_t k = 0; k < 8; k++) {
    readSensors();
    if (noiseCnt >= 1) votes++;
    delay(1);
  }
  ex.S = (votes >= 5);
  ex.L = (popcount16(latchL) >= 2) || (bestL >= WING_RUN_MIN) || (midBestL >= MID_RUN_MIN);
  ex.R = (popcount16(latchR) >= 2) || (bestR >= WING_RUN_MIN) || (midBestR >= MID_RUN_MIN);
  return ex;
}

void finishAtEnd(bool dry) {
  setEndLed(true);
  motorsShortBrake(); delay(60); motorsStop();
  runFinalMs = millis() - runStartMs;
  if (dry) {
    if (cfg[P_PLANNER] == 1) {
      bool planned = false;
      if (!graphBad) planned = planShortest();        // overwrites path[] with the shortest L/S/R plan
      if (planned) pathKind = 'G';
      else {
        // v3: the frozen first-END prefix is always a route that physically worked.
        if (pathLenAtEnd) { pathLen = pathLenAtEnd; rawOverflow = false; }
        if (rawOverflow) { pathLen = 0; pathKind = '-'; }
        else { compressPath(); pathKind = 'R'; }       // raw route, dead-end ('B') detours pruned
      }
    } else { compressPath(); pathKind = 'C'; }
    savePath();
  }
  isDry = dry;
  scr = SCR_DONE;
  displayBlocking();
}

static bool execTurn(char t, const Exits &ex, bool deadEnd, RunResult *res) {
  bool ok = true;
  uint32_t tp0 = millis();
  if (t == 'L')      ok = pivotRecover(-1, false, 0, cfg[P_TURN_PWM]);
  else if (t == 'R') ok = pivotRecover(+1, false, 0, cfg[P_TURN_PWM]);
  else if (t == 'B' || t == 'U') {
    int8_t dir = cfg[P_UTURN_DIR] ? 1 : -1;
    if (deadEnd) ok = pivotRecover(dir, true, 0, cfg[P_UTURN_PWM]);
    else {
      uint8_t skip = (dir > 0) ? (ex.R ? 1 : 0) : (ex.L ? 1 : 0);   // side line passed on the way round
      ok = pivotRecover(dir, false, skip, cfg[P_UTURN_PWM]);
    }
  }
  if (!ok) { motorsStop(); *res = RES_FAIL; return false; }
  if (t == 'L' || t == 'R') {                           // a measured right angle teaches the heading integrator
    int32_t u = 2L * (cfg[P_TURN_PWM] - cfg[P_DEADB]) * (int32_t)(millis() - tp0);
    if (u > 20000 && u < 120000) y90 = (3 * y90 + u) / 4;
  }
  return true;
}

// after first END contact (explore-more): brake, reverse straight until the array sees only the thin line again,
// then U-turn on the stem (any-line pivot).  The LED stays ON.
static bool backOutOfEnd(RunResult *res) {
  brakeStop(NODE_BRAKE_REV_MS, NODE_BRAKE_HOLD_MS);
  setMotors(-cfg[P_CREEP_PWM], -cfg[P_CREEP_PWM]);
  uint32_t t0 = millis(); uint8_t ok = 0;
  while (millis() - t0 < 2000) {
    readSensors();
    bool thin = !isEndWide() && actCnt >= 1 && actCnt <= refWidth + 2;
    ok = thin ? (ok + 1) : 0;
    if (ok >= 4) break;
    if (abortHeld()) { motorsStop(); *res = RES_ABORT; return false; }
  }
  uint32_t t1 = millis();                              // all sensors are out of the box => the axle is already one sensor-
  while (millis() - t1 < END_BACKOUT_MARGIN_MS) readSensors();         // distance outside it; the wings (radius < D) cannot reach the box
  motorsStop();
  // centre-partition lock (not any-line): the swept-back wings may still brush the white box during the turn
  return pivotRecover(cfg[P_UTURN_DIR] ? 1 : -1, false, 0, cfg[P_UTURN_PWM]);
}

static void consumeBack() { if (replayIdx < pathLen && path[replayIdx] == 'B') replayIdx++; }

bool handleNode(bool dry, RunResult *res) {
  Exits ex = scanNode();
  bool useG = dry && cfg[P_PLANNER] == 1 && !graphBad;
  if (cfg[P_CREEP_PWM] > cfg[P_DEADB])
    legAcc += vbatAdj((uint32_t)(cfg[P_CREEP_PWM] - cfg[P_DEADB]) * (uint32_t)cfg[P_NODE_CREEP]);
  if (ex.endBox) {
    if (useG) {
      graphArrive(K_END, 1 << ((gHead + 2) & 3));
      // a U-turn in place needs ~2.5 sensor-distances of line between the box and the previous junction
      uint16_t cu = cfg[P_CREEP_MM] / MM_PER_UNIT;       // creep distance ~ one sensor-to-axle distance
      if (cfg[P_EXPLORE] && !exploreMore && !graphBad && (uint16_t)(pendLen * 2) >= (uint16_t)(3 * cu) && ((millis() - runStartMs) / 1000UL) < (uint32_t)cfg[P_EXPLORE_S]) {
        // v3: bank everything we have already earned BEFORE leaving the box again:
        //     the LED is on, the route that works is stored in EEPROM, 30+5 points are safe.
        pathLenAtEnd = pathLen;
        { uint8_t keep = pathLen; char tmp[RAW_MAX];
          memcpy(tmp, path, keep);
          compressPath(); savePath();                   // safety net in EEPROM
          memcpy(path, tmp, keep); pathLen = keep; }    // restore the un-compressed prefix
        runFinalMs = millis() - runStartMs;
        delay(600);                                     // let the judges see the LED on the box
        endNode = curNode; exploreMore = true;
        uint8_t b = (gHead + 2) & 3;
        if (!backOutOfEnd(res)) return true;
        graphTurnHeading('B'); graphBeginEdge(endNode, b);
        armNow = true;                                   // a junction may already be under the sensors after the turn
        return false;
      }
    }
    finishAtEnd(dry); *res = RES_END; return true;
  }
  nodeCount++;
  uint8_t n = (ex.L ? 1 : 0) + (ex.S ? 1 : 0) + (ex.R ? 1 : 0);
  char tok;
  if (n == 0) {                                       // dead end at a node
    tok = 'B';
    if (dry) {
      if (useG) { int8_t v = graphArrive(K_DEAD, 1 << ((gHead + 2) & 3)); if (v >= 0 && !graphBad) { uint8_t b = (gHead + 2) & 3; graphBeginEdge(v, b); } }
      logToken('B');
    } else consumeBack();
  } else if (n == 1) {                                // corner: forced, not a decision
    tok = ex.L ? 'L' : (ex.R ? 'R' : 'S');
    if (useG && tok != 'S') graphCorner(tok);
  } else {                                            // real junction
    junctionCount++;
    if (dry) {
      int8_t v = -1;
      if (useG) {
        uint8_t m = 1 << ((gHead + 2) & 3);
        if (ex.L) m |= 1 << ((gHead + 3) & 3);
        if (ex.S) m |= 1 << gHead;
        if (ex.R) m |= 1 << ((gHead + 1) & 3);
        v = graphArrive(K_JUNC, m);
      }
      if (isDry) decCount++;
      // v19: RAND fallback - too many decisions without reaching the box means the map is lying: stop trusting it
      if (cfg[P_RANDAFTER] && isDry && endNode < 0 && decCount > (uint16_t)cfg[P_RANDAFTER] * 2) graphBad = true;
      if (v >= 0 && !graphBad) tok = graphDecide((uint8_t)v, ex);
      else tok = pickExit(ex, true);
      escapeFlag = false;
      logToken(tok == 'B' ? 'U' : tok);               // 'U' = junction U-turn (never pruned as a dead end)
      if (v >= 0 && !graphBad) { uint8_t ad = absDir(tok); graphBeginEdge(v, ad); }
    } else {
      char want = (replayIdx < pathLen) ? path[replayIdx] : 0;
      replayIdx++;
      if (want && exitAvail(want, ex)) tok = (want == 'U') ? 'B' : want;
      else { mismatchFlag = true; tok = pickExit(ex, false); }
    }
  }
  if (!execTurn(tok, ex, n == 0, res)) return true;
  return false;
}

bool handleVoid(bool dry, RunResult *res) {
  brakeStop(BRAKE_REV_MS, BRAKE_HOLD_MS);
  // v18: the line ended UNDER THE ARRAY, i.e. ~200 mm in front of the axle.  Pivoting here would sweep the
  //      array past the line behind us (and, near a corner, lock onto the wrong arm).  Drive on blind until the
  //      axle is at the tip - the same distance the junction creep covers, less the margin already travelled
  //      - and U-turn THERE.  If the line shows up again meanwhile it was only a gap: carry on following.
  {
    uint32_t blind = (uint32_t)cfg[P_NODE_CREEP] * 85UL / 100UL;
    setMotors(cfg[P_CREEP_PWM], cfg[P_CREEP_PWM]);
    uint32_t t0 = millis();
    while (millis() - t0 < blind) { readSensors(); if (noiseCnt > 0) { motorsStop(); return false; } }
    brakeStop(NODE_BRAKE_REV_MS, NODE_BRAKE_HOLD_MS);
    if (cfg[P_CREEP_PWM] > cfg[P_DEADB]) legAcc += (uint32_t)(cfg[P_CREEP_PWM] - cfg[P_DEADB]) * blind;
  }
  nodeCount++;
  bool useG = dry && cfg[P_PLANNER] == 1 && !graphBad;
  Exits none = { false, false, false, false };
  if (dry) {
    if (useG) { int8_t v = graphArrive(K_DEAD, 1 << ((gHead + 2) & 3)); if (v >= 0 && !graphBad) { uint8_t b = (gHead + 2) & 3; graphBeginEdge(v, b); } }
    logToken('B');
  } else consumeBack();
  if (!execTurn('B', none, true, res)) return true;
  return false;
}

// ============================================================================
// 14. MAZE RUN
// ============================================================================
RunResult runMaze(bool dry) {
  isDry = dry;
  junctionCount = 0; nodeCount = 0; replayIdx = 0; decCount = 0; pathLenAtEnd = 0;
  mismatchFlag = false; escapeFlag = false; forbidTok = 0; rawOverflow = false; exploreMore = false; endNode = -1;
  if (dry) { pathLen = 0; pathKind = '-'; }
  if (dry && cfg[P_PLANNER] == 1) graphInit(); else { nNodes = 0; graphBad = false; }
  fallbackSeed = (uint16_t)(millis() | 1);          // v12: seed the fallback shuffle
  setEndLed(false);
  prevErr = 0; curSpeed = cfg[P_APPR_SPD]; cleanSince = 0; yawAcc = 0; yawLp = 0; yawT = micros();
  nodeArmed = true; quietFlag = false; rearmAt = 0;
  bool voidActive = false; uint32_t voidSince = 0;
  bool boostAllowed = boostMode && (!dry || cfg[P_BOOST_DRY]);
  int16_t baseSpd = dry ? cfg[P_DRY_SPD] : cfg[P_ACT_SPD];
  int32_t kp10 = cfg[P_KP10], kd = cfg[P_KD];       // integer PID (no float library): KP is stored x10
  bool trackLeg = dry && cfg[P_PLANNER] == 1;
  runStartMs = millis();
  scr = SCR_RUN; displayBlocking();
  uint32_t tLoop = micros();

  for (;;) {
    while ((uint32_t)(micros() - tLoop) < CONTROL_PERIOD_US) { }
    tLoop = micros();
    readSensors();
    if (abortHeld()) { motorsStop(); return RES_ABORT; }
    if (cfg[P_RUN_DISP]) displayService();
    uint32_t now = millis();
    if (trackLeg && curSpeed > cfg[P_DEADB])
      legAcc += vbatAdj((uint32_t)(curSpeed - cfg[P_DEADB]) * (CONTROL_PERIOD_US / 1000UL));

    if (!nodeArmed) {
      if ((actMask & MASK_OUTER) == 0) {
        if (!quietFlag) { quietFlag = true; quietSince = now; }
        else if (now - quietSince >= REARM_QUIET_MS && now >= rearmAt) nodeArmed = true;
      } else quietFlag = false;
    }
    RunResult res = RES_END;

    if (noiseCnt == 0 && !isEndWide()) {              // VOID: no signal anywhere
      if (!voidActive) { voidActive = true; voidSince = now; }
      if (now - voidSince >= VOID_CONFIRM_MS) {
        voidActive = false;
        if (handleVoid(dry, &res)) return res;
        yawAcc = 0; yawT = micros();
        nodeArmed = false; quietFlag = false; rearmAt = millis() + cfg[P_COOLDOWN];
        prevErr = 0; curSpeed = cfg[P_APPR_SPD]; cleanSince = 0;
        tLoop = micros();
      }
      continue;
    }
    voidActive = false;

    bool outer   = (actMask & MASK_OUTER) != 0;
    bool peaks   = (actMask & (MASK_PEAK_L | MASK_PEAK_R)) != 0;
    uint16_t ct  = thick10(ctrCnt);
    bool wideCue = (ct >= (uint16_t)cfg[P_WIDE_X10]);
    bool endWide = isEndWide();

    if (endWide || (nodeArmed && outer && (wideCue || peaks))) {
      if (handleNode(dry, &res)) return res;
      yawAcc = 0; yawT = micros();
      nodeArmed = armNow; quietFlag = false; rearmAt = armNow ? 0 : millis() + cfg[P_COOLDOWN]; armNow = false;
      prevErr = 0; curSpeed = cfg[P_APPR_SPD]; cleanSince = 0;
      tLoop = micros();
      continue;
    }

    bool approach = nodeArmed && (outer || wideCue);
    int16_t pos = linePosition();
    int16_t err = pos;
    if (approach && wideCue) err = 0;
    int16_t d = err - prevErr;
    prevErr = err;
    int32_t corr = (kp10 * err) / 10 + kd * d;
    // v6: path curvature = differential / speed, so a fixed correction over-steers at creep and
    //     under-steers at boost.  Scaling by curSpeed/ACT speed makes the PATH speed-independent,
    //     and leaves tuning done at ACT speed exactly as it was.
    if (cfg[P_PIDSCL]) {
      int16_t ref = cfg[P_ACT_SPD]; if (ref < 1) ref = 1;
      int16_t sp  = curSpeed;       if (sp < 0)  sp = 0;
      corr = (corr * (int32_t)sp) / (int32_t)ref;
    }
    if (corr > 400) corr = 400;                       // keep the correction inside int16 / PWM range
    if (corr < -400) corr = -400;

    int16_t target = baseSpd;
    if (boostAllowed) {
      int16_t ae = (pos < 0) ? -pos : pos;
      bool clean = (ae <= cfg[P_BOOST_ERR]) && ((actMask & MASK_OUTER) == 0) && (ct <= BOOST_THICK_MAX_X10);
      if (clean) {
        if (!cleanSince) cleanSince = now | 1;
        if (now - cleanSince >= (uint32_t)cfg[P_BOOST_ARM]) target = cfg[P_BOOST_SPD];
      } else cleanSince = 0;
    }
    if (approach) target = cfg[P_APPR_SPD];
    if (target < curSpeed) {
      if (curSpeed - target >= BOOST_CUT_MIN_DROP) { motorsShortBrake(); delay(BOOST_CUT_BRAKE_MS); tLoop = micros(); }
      curSpeed = target;
    } else {
      curSpeed += cfg[P_ACCEL];
      if (curSpeed > target) curSpeed = target;
    }
    int16_t l = (int16_t)(curSpeed + corr);
    int16_t r = (int16_t)(curSpeed - corr);
    if (l < -cfg[P_MAX_REV]) l = -cfg[P_MAX_REV];
    if (r < -cfg[P_MAX_REV]) r = -cfg[P_MAX_REV];
    setMotors(l, r);
    if (trackLeg && !graphBad) {                      // v18: a corner followed by the PID alone still turns the heading
      uint32_t nu = micros(); int32_t dtu = (int32_t)(nu - yawT); yawT = nu;
      if (dtu > 8000) dtu = 8000;
      int32_t el = (l > cfg[P_DEADB]) ? l - cfg[P_DEADB] : (l < -cfg[P_DEADB]) ? l + cfg[P_DEADB] : 0;
      int32_t er = (r > cfg[P_DEADB]) ? r - cfg[P_DEADB] : (r < -cfg[P_DEADB]) ? r + cfg[P_DEADB] : 0;
      int32_t diff = (el - er) * 16;
      yawLp += (diff - yawLp) / 1024;                 // slow bias (motor mismatch) is not rotation
      yawAcc += ((((diff - yawLp) / 16) * dtu) / 1000);
      int32_t thr = (y90 / 20) * 11;
      if (yawAcc > thr)       { yawAcc -= y90; graphCorner('R'); }
      else if (yawAcc < -thr) { yawAcc += y90; graphCorner('L'); }
    }
  }
}

// ============================================================================
// 15. STATE HANDLERS
// ============================================================================
void startRun(bool dry) {
  if (!calValid) { showMsg(MSG_NO_CAL, 1200); state = STATE_IDLE; scr = SCR_MENU; return; }
  if (!dry && pathLen == 0) { showMsg(MSG_NO_PATH, 1200); state = STATE_IDLE; scr = SCR_MENU; return; }
  showMsg(MSG_STARTING, START_DELAY_MS);
  RunResult r = runMaze(dry);
  if (r == RES_END) { state = STATE_FINISHED; return; }
  motorsStop();
  showMsg(r == RES_FAIL ? MSG_TURN_FAIL : MSG_ABORT, 1500);
  state = STATE_IDLE; scr = SCR_MENU;
}
void menuStep() {
  if (pressedEdge(BUTTON_UP_PIN))   { menuItem = (menuItem + MENU_ITEMS - 1) % MENU_ITEMS; }
  if (pressedEdge(BUTTON_DOWN_PIN)) { menuItem = (menuItem + 1) % MENU_ITEMS; }
  if (pressedEdge(BUTTON_SELECT_PIN)) {
    switch (menuItem) {
      case 0: state = STATE_CALIBRATE;   break;
      case 1: state = STATE_DRY_RUN;     break;
      case 2: state = STATE_ACTUAL_RUN;  break;
      case 3: boostMode = !boostMode; saveBoost(); break;
      case 4: cfg[P_EXPLORE] = cfg[P_EXPLORE] ? 0 : 1; saveCfg(); break;   // post-END exploration on/off
      case 5: state = STATE_SENSOR_VIEW; break;
      case 6: state = STATE_SETTINGS; cfgSel = 0; setEdit = false; break;
      default: state = STATE_TEST;       break;
    }
    return;
  }
  scr = SCR_MENU; displayService();
}
void finishedStep() {
  scr = SCR_DONE; displayService();
  if (pressedEdge(BUTTON_SELECT_PIN) || pressedEdge(BUTTON_DOWN_PIN)) { setEndLed(false); state = STATE_IDLE; scr = SCR_MENU; }
}
void viewStep() {
  readSensors(); scr = SCR_VIEW; displayService();
  if (pressedEdge(BUTTON_SELECT_PIN) || pressedEdge(BUTTON_DOWN_PIN)) { state = STATE_IDLE; scr = SCR_MENU; }
}
// v15: list mode  - UP/DOWN scroll, SELECT edits the highlighted item (last item = SAVE & EXIT)
//      edit mode  - UP = value+, DOWN = value- (auto-repeat), SELECT = back to the list
void settingsStep() {
  scr = SCR_SET;
  if (!setEdit) {
    if (pressedEdge(BUTTON_UP_PIN))   cfgSel = cfgPrev(cfgSel);
    if (pressedEdge(BUTTON_DOWN_PIN)) cfgSel = cfgNext(cfgSel);
    if (pressedEdge(BUTTON_SELECT_PIN)) {
      if (cfgSel == N_CFG) { saveCfg(); showMsg(MSG_SAVED, 700); state = STATE_IDLE; scr = SCR_MENU; return; }
      setEdit = true;
    }
  } else {
    int16_t lo = (int16_t)pgm_read_word(&CFG_MIN[cfgSel]), hi = (int16_t)pgm_read_word(&CFG_MAX[cfgSel]);
    int16_t st = (int16_t)pgm_read_byte(&CFG_STEP[cfgSel]);
    if (repeatPress(BUTTON_UP_PIN))   { cfg[cfgSel] += st; if (cfg[cfgSel] > hi) cfg[cfgSel] = hi; }
    if (repeatPress(BUTTON_DOWN_PIN)) { cfg[cfgSel] -= st; if (cfg[cfgSel] < lo) cfg[cfgSel] = lo; }
    if (pressedEdge(BUTTON_SELECT_PIN)) setEdit = false;
  }
  displayService();
}
// v6: find the PWM at which the wheels actually break away.  accScale and the planner's junction
// cost both divide by (pwm - DEADBAND), so a guessed deadband skews every distance in the graph.
// A PIVOT is used, not a straight drive: pivoting sweeps the line ACROSS the array, which the
// sensors can see, whereas driving along a line looks identical whether or not you are moving.
// Needs a valid calibration and the bot sitting on a line.
static int16_t measureDeadband() {
  if (!calValid) return cfg[P_DEADB];
  readSensors();
  if (actCnt == 0) return cfg[P_DEADB];              // not on a line: nothing to watch
  int16_t p0 = linePosition(), found = -1;
  for (int16_t p = DEADB_TEST_MIN; p <= DEADB_TEST_MAX && found < 0; p += DEADB_TEST_STEP) {
    setMotors(p, -p);
    uint32_t t0 = millis();
    while (millis() - t0 < DEADB_TEST_DWELL) {
      readSensors();
      int16_t d = linePosition() - p0;
      if (d < 0) d = -d;
      if (actCnt > 0 && d >= DEADB_TEST_MOVE) { found = p; break; }
      if (abortHeld()) { motorsStop(); return cfg[P_DEADB]; }
    }
  }
  motorsStop();
  if (found < 0) return cfg[P_DEADB];
  setMotors(-found, found); delay(DEADB_TEST_DWELL); motorsStop();   // roughly undo the pivot
  return found;
}
void testStep() {
  setEndLed(true); delay(800); setEndLed(false);
  setMotors(100, 0); delay(350); motorsStop(); delay(150);
  setMotors(0, 100); delay(350); motorsStop();
  delay(600);
  int16_t db = measureDeadband();                // v6: measure DEADBAND first...
  if (db != cfg[P_DEADB]) {
    int16_t lo = (int16_t)pgm_read_word(&CFG_MIN[P_DEADB]), hi = (int16_t)pgm_read_word(&CFG_MAX[P_DEADB]);
    cfg[P_DEADB] = (db < lo) ? lo : (db > hi) ? hi : db;
    saveCfg();
  }
  testVal = cfg[P_DEADB];
  showMsg(MSG_DEADB, 1400);
  delay(1500);                                   // ...then the creep test: mark the wheels,
  setMotors(cfg[P_CREEP_PWM], cfg[P_CREEP_PWM]); delay(cfg[P_NODE_CREEP]); brakeStop(NODE_BRAKE_REV_MS, NODE_BRAKE_HOLD_MS);
  state = STATE_IDLE; scr = SCR_MENU;            // measure how far it went -> SETTINGS > CREEP mm
}

// v14.1: CALIBRATE opens this picker.  UP/DOWN move, SELECT = go.  Returns 0 HAND, 1 AUTO, 2 BACK.
static uint8_t calModeMenu() {
  calModeSel = 0; scr = SCR_CALMODE;
  for (;;) {
    if (pressedEdge(BUTTON_UP_PIN))     calModeSel = (calModeSel + 2) % 3;
    if (pressedEdge(BUTTON_DOWN_PIN))   calModeSel = (calModeSel + 1) % 3;
    if (pressedEdge(BUTTON_SELECT_PIN)) return calModeSel;
    displayService();
  }
}

// ============================================================================
// 16. ENTRY POINTS
// ============================================================================
void setup() {
  pinMode(S0, OUTPUT); pinMode(S1, OUTPUT); pinMode(S2, OUTPUT); pinMode(S3, OUTPUT);
  pinMode(BUTTON_UP_PIN, INPUT_PULLUP);
  pinMode(BUTTON_DOWN_PIN, INPUT_PULLUP);
  pinMode(BUTTON_SELECT_PIN, INPUT_PULLUP);
  pinMode(led, OUTPUT);
  pinMode(END_LED_PIN, OUTPUT);
  pinMode(left_motor_forward, OUTPUT);  pinMode(left_motor_backward, OUTPUT);
  pinMode(right_motor_forward, OUTPUT); pinMode(right_motor_backward, OUTPUT);
  pinMode(left_motor_speed, OUTPUT);    pinMode(right_motor_speed, OUTPUT);
  motorsStop();
  setEndLed(false);
  ADCSRA = (ADCSRA & ~0x07) | ADC_PRESCALER_BITS;
  u8g.setColorIndex(1);
  loadCfg();
  loadCalibration();
  loadPath();
  state = STATE_IDLE; scr = SCR_MENU;
}
void loop() {
  switch (state) {
    case STATE_IDLE:        menuStep();             break;
    case STATE_CALIBRATE:   { uint8_t m = calModeMenu(); if (m < 2) runTahmidCalibration(m == 1); state = STATE_IDLE; scr = SCR_MENU; break; }
    case STATE_DRY_RUN:     startRun(true);         break;
    case STATE_ACTUAL_RUN:  startRun(false);        break;
    case STATE_FINISHED:    finishedStep();         break;
    case STATE_SENSOR_VIEW: viewStep();             break;
    case STATE_SETTINGS:    settingsStep();         break;
    case STATE_TEST:        testStep();             break;
  }
}
